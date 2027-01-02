#include "city/wire/visual_delta.hpp"
#include "city/wire/line_fitting.hpp"

#include "curve_parts.hpp"
#include "../../geometry/curve_support.hpp"
#include "../../geometry/connection_bend.hpp"

#include "city/wire/core_view.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "city/wire/coord_utils.hpp"

#include "city/wire/variation.hpp"

#include <bit>
#include "../../support/hash_mix.hpp"
#include "../../support/instrumentation.hpp"
#include "out.hpp"
#include "model_assembly.hpp"
#include "model_placement_rules.hpp"
#include "mount_graph.hpp"
#include "row_representation.hpp"
#include "span_visual_assembly.hpp"
#include "../../geometry/detail_curve_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace city::wire::generation::backbone {
namespace {

constexpr double kNodePatchHorizontalLengthM = 0.35;
constexpr double kNodePatchMaxSpanFraction = 0.25;
constexpr double kPatchMetersPerSegment = 0.08;
constexpr double kPatchRadiansPerSegment = 0.17453292519943295;

struct curve_endpoint_ref {
  CableSectionKey section_key{};
  ObjectId node_id = kInvalidObjectId;
  ObjectId edge_id = kInvalidObjectId;
  ObjectId edge_bundle_id = kInvalidObjectId;
  ObjectId bundle_id = kInvalidObjectId;
  ObjectId port_id = kInvalidObjectId;
  ObjectId jumper_peer_port_id = kInvalidObjectId;
  ObjectId continuation_span_id = kInvalidObjectId;
  BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
  std::size_t lane_index = 0;
  PoleTypeId pole_type_id = kInvalidPoleTypeId;
  int band_id = 0;
  SavedBackboneRowKey row_key{};
  Vec3d point{};
  Vec3d away_from_node{};
  SourceEdgeProjectionRef source_projection{};
  double span_length_m = 0.0;
  std::size_t source_curve_index = std::numeric_limits<std::size_t>::max();
  bool has_curve_tangent = false;
  bool is_start = true;
  std::optional<double> grip_distance_m;
};

struct curve_patch_key {
  ObjectId node_id = kInvalidObjectId;
  BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
  std::size_t lane_index = 0;
  PoleTypeId pole_type_id = kInvalidPoleTypeId;
  int band_id = 0;
  std::uint64_t rule_owner_id = 0;
  CableSectionRuleId rule_id = 0;
  std::size_t instance_index = 0;
};

struct curve_boundary_key {
  CableSectionKey section_key{};
  bool is_start = true;
};

struct curve_boundary {
  CableSectionKey section_key{};
  bool is_start = true;
  Vec3d attachment_point{};
  double horizontal_length_m = 0.0;
  double source_u = 0.0;
  Vec3d point{};
  Vec3d tangent{};
};

struct curve_patch_spec {
  curve_patch_key key{};
  curve_endpoint_ref a{};
  curve_endpoint_ref b{};
  Vec3d attachment_point{};
};

struct source_lead_spec {
  curve_endpoint_ref endpoint{};
  curve_boundary branch_boundary{};
  ObjectId source_span_id = kInvalidObjectId;
  Vec3d source_point{};
  Vec3d source_tangent{};
};

struct continuity_endpoint_key {
  ObjectId node_id = kInvalidObjectId;
  ObjectId edge_bundle_id = kInvalidObjectId;
  std::size_t lane_index = 0;
};

struct visual_cable_section {
  CableSectionLayout layout{};
  ObjectId start_node_id = kInvalidObjectId;
  ObjectId end_node_id = kInvalidObjectId;
  ObjectId start_port_id = kInvalidObjectId;
  ObjectId end_port_id = kInvalidObjectId;
  ObjectId start_jumper_peer_port_id = kInvalidObjectId;
  ObjectId end_jumper_peer_port_id = kInvalidObjectId;
  SavedBackboneRowKey start_row_key{};
  SavedBackboneRowKey end_row_key{};
  SourceEdgeProjectionRef start_source_projection{};
  SourceEdgeProjectionRef end_source_projection{};
  std::size_t source_curve_index = std::numeric_limits<std::size_t>::max();
};

bool same_cable_section(const CableSectionKey& a, const CableSectionKey& b) {
  return a.logical_span_id == b.logical_span_id && a.edge_bundle_id == b.edge_bundle_id &&
         a.rule_owner_id == b.rule_owner_id && a.rule_id == b.rule_id &&
         a.instance_index == b.instance_index;
}

bool cable_section_less_for_run(const CableSectionKey& a, const CableSectionKey& b) {
  if (a.edge_bundle_id != b.edge_bundle_id) {
    return a.edge_bundle_id < b.edge_bundle_id;
  }
  if (a.logical_span_id != b.logical_span_id) {
    return a.logical_span_id < b.logical_span_id;
  }
  if (a.rule_owner_id != b.rule_owner_id) {
    return a.rule_owner_id < b.rule_owner_id;
  }
  if (a.rule_id != b.rule_id) {
    return a.rule_id < b.rule_id;
  }
  return a.instance_index < b.instance_index;
}

using support::hash_combine;

struct decoration_socket_ref {
  const ModelAssemblyTemplate* assembly = nullptr;
  const ModelAssemblyPart* part = nullptr;
  const ModelAssemblySocket* socket = nullptr;
  ConnectionCategory category = ConnectionCategory::kLowVoltage;
  std::size_t index = 0;
  std::size_t ordinal = 0;
};

std::vector<decoration_socket_ref> decoration_sockets(const ModelAssemblyTemplate& assembly) {
  std::vector<decoration_socket_ref> out{};
  std::size_t ordinal = 0;
  for (const ModelAssemblyPart& part : assembly.parts) {
    for (const ModelAssemblySocket& socket : part.sockets) {
      const auto connection = connection_socket(socket.name);
      if (!connection) continue;
      out.push_back({&assembly, &part, &socket, connection->category, connection->index, ordinal++});
    }
  }
  return out;
}



CableRunId run_id_from_canonical_section(const CableSectionKey& key) {
  std::uint64_t hash = hash_combine(0, static_cast<std::uint64_t>(key.edge_bundle_id));
  hash = hash_combine(hash, static_cast<std::uint64_t>(key.logical_span_id));
  hash = hash_combine(hash, key.rule_owner_id);
  hash = hash_combine(hash, static_cast<std::uint64_t>(key.rule_id));
  hash = hash_combine(hash, static_cast<std::uint64_t>(key.instance_index));
  return hash == 0 ? 1 : hash;
}

struct cable_run_assignment {
  CableSectionKey section_key{};
  std::size_t parent = 0;
  CableSectionKey canonical_key{};
  CableRunId run_id = 0;
};

struct cable_section_key_hash {
  std::size_t operator()(const CableSectionKey& key) const {
    std::uint64_t hash = hash_combine(0, static_cast<std::uint64_t>(key.edge_bundle_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.logical_span_id));
    hash = hash_combine(hash, key.rule_owner_id);
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.rule_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.instance_index));
    return static_cast<std::size_t>(hash);
  }
};

struct cable_section_key_equal {
  bool operator()(const CableSectionKey& a, const CableSectionKey& b) const {
    return same_cable_section(a, b);
  }
};

struct cable_run_assignments {
  std::vector<cable_run_assignment> items{};
  std::unordered_map<CableSectionKey, std::size_t, cable_section_key_hash, cable_section_key_equal>
      index_by_section{};
};

std::size_t find_run_root(cable_run_assignments* assignments, std::size_t index) {
  std::size_t parent = assignments->items[index].parent;
  if (parent != index) {
    parent = find_run_root(assignments, parent);
    assignments->items[index].parent = parent;
  }
  return parent;
}

std::size_t ensure_run_section(cable_run_assignments* assignments, const CableSectionKey& key) {
  if (const auto found = assignments->index_by_section.find(key);
      found != assignments->index_by_section.end()) {
    return found->second;
  }
  const std::size_t index = assignments->items.size();
  assignments->items.push_back({key, index, key, 0});
  assignments->index_by_section.emplace(key, index);
  return index;
}

void union_run_sections(cable_run_assignments* assignments, const CableSectionKey& a,
                        const CableSectionKey& b) {
  const std::size_t a_index = ensure_run_section(assignments, a);
  const std::size_t b_index = ensure_run_section(assignments, b);
  const std::size_t a_root = find_run_root(assignments, a_index);
  const std::size_t b_root = find_run_root(assignments, b_index);
  if (a_root == b_root) {
    return;
  }
  const CableSectionKey canonical =
      cable_section_less_for_run(assignments->items[a_root].canonical_key,
                                 assignments->items[b_root].canonical_key)
          ? assignments->items[a_root].canonical_key
          : assignments->items[b_root].canonical_key;
  assignments->items[b_root].parent = a_root;
  assignments->items[a_root].canonical_key = canonical;
}

cable_run_assignments derive_cable_run_ids(const std::vector<visual_cable_section>& sections,
                                           const std::vector<curve_patch_spec>& patch_specs) {
  cable_run_assignments assignments{};
  assignments.items.reserve(sections.size());
  assignments.index_by_section.reserve(sections.size());
  for (const visual_cable_section& section : sections) {
    ensure_run_section(&assignments, section.layout.key);
  }
  for (const curve_patch_spec& spec : patch_specs) {
    union_run_sections(&assignments, spec.a.section_key, spec.b.section_key);
  }
  for (std::size_t index = 0; index < assignments.items.size(); ++index) {
    cable_run_assignment& assignment = assignments.items[index];
    const std::size_t root = find_run_root(&assignments, index);
    const CableSectionKey& canonical = assignments.items[root].canonical_key;
    assignment.run_id = run_id_from_canonical_section(canonical);
  }
  return assignments;
}

CableRunId run_id_for_section(const cable_run_assignments& assignments, const CableSectionKey& key) {
  const auto found = assignments.index_by_section.find(key);
  return found == assignments.index_by_section.end() ? 0 : assignments.items[found->second].run_id;
}

bool same_key(const curve_patch_key& a, const curve_patch_key& b) {
  return a.node_id == b.node_id && a.bundle_template_id == b.bundle_template_id &&
         a.lane_index == b.lane_index && a.pole_type_id == b.pole_type_id &&
         a.band_id == b.band_id && a.rule_owner_id == b.rule_owner_id &&
         a.rule_id == b.rule_id && a.instance_index == b.instance_index;
}

curve_patch_key patch_key_for(const curve_endpoint_ref& endpoint) {
  return {endpoint.node_id, endpoint.bundle_template_id, endpoint.lane_index,
          endpoint.pole_type_id, endpoint.band_id, endpoint.section_key.rule_owner_id,
          endpoint.section_key.rule_id, endpoint.section_key.instance_index};
}

struct curve_patch_key_hash {
  std::size_t operator()(const curve_patch_key& key) const {
    std::uint64_t hash = hash_combine(0, static_cast<std::uint64_t>(key.node_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.bundle_template_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.lane_index));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.pole_type_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.band_id));
    hash = hash_combine(hash, key.rule_owner_id);
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.rule_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.instance_index));
    return static_cast<std::size_t>(hash);
  }
};

struct curve_patch_key_equal {
  bool operator()(const curve_patch_key& a, const curve_patch_key& b) const {
    return same_key(a, b);
  }
};

bool same_boundary_key(const curve_boundary_key& a, const curve_boundary_key& b) {
  return same_cable_section(a.section_key, b.section_key) && a.is_start == b.is_start;
}

struct curve_boundary_key_hash {
  std::size_t operator()(const curve_boundary_key& key) const {
    std::uint64_t hash = hash_combine(0, static_cast<std::uint64_t>(key.section_key.edge_bundle_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.section_key.logical_span_id));
    hash = hash_combine(hash, key.section_key.rule_owner_id);
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.section_key.rule_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.section_key.instance_index));
    hash = hash_combine(hash, key.is_start ? 1u : 0u);
    return static_cast<std::size_t>(hash);
  }
};

struct curve_boundary_key_equal {
  bool operator()(const curve_boundary_key& a, const curve_boundary_key& b) const {
    return same_boundary_key(a, b);
  }
};

struct continuity_endpoint_key_hash {
  std::size_t operator()(const continuity_endpoint_key& key) const {
    std::uint64_t hash = hash_combine(0, static_cast<std::uint64_t>(key.node_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.edge_bundle_id));
    hash = hash_combine(hash, static_cast<std::uint64_t>(key.lane_index));
    return static_cast<std::size_t>(hash);
  }
};

struct continuity_endpoint_key_equal {
  bool operator()(const continuity_endpoint_key& a, const continuity_endpoint_key& b) const {
    return a.node_id == b.node_id && a.edge_bundle_id == b.edge_bundle_id &&
           a.lane_index == b.lane_index;
  }
};

AABBd curve_part_bounds(const std::vector<Vec3d>& pts) {
  AABBd out{};
  if (pts.empty()) {
    return out;
  }
  out.min = pts.front();
  out.max = pts.front();
  for (const Vec3d& p : pts) {
    out.min.x = std::min(out.min.x, p.x);
    out.min.y = std::min(out.min.y, p.y);
    out.min.z = std::min(out.min.z, p.z);
    out.max.x = std::max(out.max.x, p.x);
    out.max.y = std::max(out.max.y, p.y);
    out.max.z = std::max(out.max.z, p.z);
  }
  return out;
}

bool finite_point(const Vec3d& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

Vec3d safe_unit(const Vec3d& value, const Vec3d& fallback) {
  // R5 fallback: legitimate degenerate patch tangent. Patch/jumper visual parts keep finite tangents at tiny boundaries.
  const double len = Length(value);
  if (len <= kLengthToleranceM) {
    return fallback;
  }
  return ScaleVec(value, 1.0 / len);
}

const SavedBackboneSpanBinding* span_binding_for(const CoreState& state, ObjectId span_id) {
  const auto it = state.view().backbone_index().span_bindings_by_span.find(span_id);
  if (it == state.view().backbone_index().span_bindings_by_span.end() || it->second.empty()) {
    return nullptr;
  }
  const std::size_t index = it->second.front();
  const SavedBackboneGraph& graph = state.view().backbone();
  if (index >= graph.span_bindings.size()) {
    return nullptr;
  }
  return &graph.span_bindings[index];
}

using boundary_index_map = std::unordered_map<curve_boundary_key, std::size_t, curve_boundary_key_hash,
                                              curve_boundary_key_equal>;

bool boundary_for(const std::vector<curve_boundary>& boundaries, const boundary_index_map& index,
                  const CableSectionKey& section_key, bool is_start, curve_boundary* out) {
  const auto it = index.find({section_key, is_start});
  if (it == index.end() || it->second >= boundaries.size()) {
    return false;
  }
  if (out != nullptr) {
    *out = boundaries[it->second];
  }
  return true;
}

curve_boundary* mutable_boundary_for(std::vector<curve_boundary>* boundaries, const boundary_index_map& index,
                                     const CableSectionKey& section_key, bool is_start) {
  if (boundaries == nullptr) {
    return nullptr;
  }
  const auto it = index.find({section_key, is_start});
  if (it == index.end() || it->second >= boundaries->size()) {
    return nullptr;
  }
  return &(*boundaries)[it->second];
}

void insert_boundary_once(std::vector<curve_boundary>* boundaries, boundary_index_map* index,
                          const curve_boundary& boundary) {
  if (boundaries == nullptr || index == nullptr) {
    return;
  }
  const curve_boundary_key key{boundary.section_key, boundary.is_start};
  if (index->find(key) != index->end()) {
    return;
  }
  (*index)[key] = boundaries->size();
  boundaries->push_back(boundary);
}

curve_boundary boundary_from_source_curve(const curve_endpoint_ref& endpoint,
                                          const DetailCurve& curve,
                                          double horizontal_length_m) {
  curve_boundary boundary{};
  boundary.section_key = endpoint.section_key;
  boundary.is_start = endpoint.is_start;
  boundary.attachment_point = endpoint.point;
  boundary.horizontal_length_m = horizontal_length_m;
  const double length_from_start = endpoint.is_start
                                       ? horizontal_length_m
                                       : std::max(0.0, curve.Length() - horizontal_length_m);
  const double u = curve.LengthToU(length_from_start);
  boundary.source_u = u;
  boundary.point = curve.EvaluatePosition(u);
  boundary.tangent = curve.EvaluateTangent(u);
  if (!endpoint.is_start) {
    boundary.tangent = ScaleVec(boundary.tangent, -1.0);
  }
  return boundary;
}

std::vector<Vec3d> trimmed_source_curve_samples(const DetailCurve& curve, double start_u, double end_u) {
  std::vector<Vec3d> samples{};
  start_u = std::clamp(start_u, 0.0, 1.0);
  end_u = std::clamp(end_u, start_u, 1.0);
  samples.reserve(curve.sample_points.size() + 2);
  samples.push_back(curve.EvaluatePosition(start_u));
  if (curve.sample_points.size() >= 2) {
    const double denominator = static_cast<double>(curve.sample_points.size() - 1);
    for (std::size_t index = 1; index + 1 < curve.sample_points.size(); ++index) {
      const double u = static_cast<double>(index) / denominator;
      if (u > start_u + kLengthToleranceM && u < end_u - kLengthToleranceM) {
        samples.push_back(curve.sample_points[index]);
      }
    }
  }
  const Vec3d end = curve.EvaluatePosition(end_u);
  if (samples.empty() || Length(end - samples.back()) > kLengthToleranceM) {
    samples.push_back(end);
  }
  return samples;
}

ObjectId saved_node_id_for_endpoint(const CoreState& state, ObjectId endpoint_node_id) {
  if (const SavedBackboneNode* node = state.view().backbone_node_for_pole(endpoint_node_id); node != nullptr) {
    return node->node_id;
  }
  if (const SavedBackboneNode* node = state.view().backbone_node(endpoint_node_id); node != nullptr) {
    return node->node_id;
  }
  return endpoint_node_id;
}

PoleTypeId pole_type_for_port(const CoreState& state, ObjectId port_id) {
  const Port* port = state.view().ports().find(port_id);
  if (port == nullptr || port->owner_pole_id == kInvalidObjectId) {
    return kInvalidPoleTypeId;
  }
  const Pole* pole = state.view().poles().find(port->owner_pole_id);
  return pole == nullptr ? kInvalidPoleTypeId : pole->pole_type_id;
}

const SavedBackbonePortBinding* port_binding_for(const CoreState& state, ObjectId edge_bundle_id,
                                                 std::size_t lane_index, ObjectId port_id) {
  const std::vector<const SavedBackbonePortBinding*> bindings =
      state.view().backbone_port_bindings_for_edge_bundle(edge_bundle_id);
  const SavedBackbonePortBinding* found = nullptr;
  for (const SavedBackbonePortBinding* binding : bindings) {
    if (binding == nullptr || binding->lane_index != lane_index || binding->port_id != port_id) {
      continue;
    }
    if (found != nullptr) {
      return nullptr;
    }
    found = binding;
  }
  return found;
}

EditResult<ObjectId> derived_jumper_peer_port(
    const CoreState& state, const SavedBackbonePortBinding& binding) {
  EditResult<ObjectId> out{};
  out.ok = true;
  const EditResult<EndpointRowRepresentation> representation =
      DeriveEndpointRowRepresentation(state, binding);
  if (!representation.ok) {
    out.ok = false;
    out.error = representation.error;
    return out;
  }
  if (!representation.value.sharp) {
    return out;
  }
  for (const SavedBackbonePortBinding* candidate :
       state.view().backbone_port_bindings_for_edge_bundle(
           representation.value.peer_edge_bundle_id)) {
    if (candidate == nullptr ||
        candidate->lane_index != representation.value.peer_lane_index ||
        candidate->row_key.node_id != binding.row_key.node_id) {
      continue;
    }
    if (out.value != kInvalidObjectId &&
        out.value != candidate->port_id) {
      out.ok = false;
      out.error =
          "backbone internal: sharp endpoint peer port is ambiguous";
      return out;
    }
    out.value = candidate->port_id;
  }
  if (out.value == kInvalidObjectId) {
    out.ok = false;
    out.error = "backbone internal: sharp endpoint peer port is missing";
  }
  return out;
}

void add_unique_incident(ObjectId edge_id, std::vector<ObjectId>* ids) {
  if (edge_id == kInvalidObjectId || ids == nullptr) {
    return;
  }
  if (std::find(ids->begin(), ids->end(), edge_id) == ids->end()) {
    ids->push_back(edge_id);
  }
}

Vec3d cubic_hermite(const Vec3d& p0, const Vec3d& m0, const Vec3d& p1, const Vec3d& m1, double t) {
  const double t2 = t * t;
  const double t3 = t2 * t;
  const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
  const double h10 = t3 - 2.0 * t2 + t;
  const double h01 = -2.0 * t3 + 3.0 * t2;
  const double h11 = t3 - t2;
  return {
      p0.x * h00 + m0.x * h10 + p1.x * h01 + m1.x * h11,
      p0.y * h00 + m0.y * h10 + p1.y * h01 + m1.y * h11,
      p0.z * h00 + m0.z * h10 + p1.z * h01 + m1.z * h11,
  };
}

double cubic_control_distance(const Vec3d& a, const Vec3d& start_direction, const Vec3d& b,
                              const Vec3d& end_direction) {
  const double chord_len = Length(b - a);
  if (chord_len <= kLengthToleranceM) {
    return 0.0;
  }
  const Vec3d start_unit = safe_unit(start_direction, {1.0, 0.0, 0.0});
  const Vec3d end_unit = safe_unit(end_direction, start_unit);
  const double dot =
      std::clamp(start_unit.x * end_unit.x + start_unit.y * end_unit.y + start_unit.z * end_unit.z,
                 -1.0, 1.0);
  const double turn_angle = std::acos(dot);
  // Cubic circular-arc approximation expressed from chord length and tangent turn angle.
  const double cos_quarter = std::cos(turn_angle * 0.25);
  const double denominator = 3.0 * cos_quarter * cos_quarter;
  return denominator <= kLengthToleranceM ? chord_len / 3.0 : chord_len / denominator;
}

std::size_t patch_segment_count(const Vec3d& a, const Vec3d& start_direction, const Vec3d& b,
                                const Vec3d& end_direction, double extra_turn_rad = 0.0) {
  const double length = Length(b - a);
  const Vec3d start_unit = safe_unit(start_direction, {1.0, 0.0, 0.0});
  const Vec3d end_unit = safe_unit(end_direction, start_unit);
  const double dot =
      std::clamp(start_unit.x * end_unit.x + start_unit.y * end_unit.y + start_unit.z * end_unit.z,
                 -1.0, 1.0);
  const double angle = std::acos(dot) + extra_turn_rad;
  const std::size_t length_segments =
      static_cast<std::size_t>(std::ceil(length / kPatchMetersPerSegment));
  const std::size_t angle_segments =
      static_cast<std::size_t>(std::ceil(angle / kPatchRadiansPerSegment));
  return std::clamp(std::max<std::size_t>({2, length_segments, angle_segments}), std::size_t{2},
                    std::size_t{32});
}

void append_cubic_section(const Vec3d& a, const Vec3d& start_tangent, const Vec3d& b,
                          const Vec3d& end_tangent, bool include_start, std::vector<Vec3d>* controls,
                          std::vector<Vec3d>* samples, double extra_turn_rad = 0.0) {
  const std::vector<Vec3d> section_controls{
      a,
      a + ScaleVec(start_tangent, 1.0 / 3.0),
      b - ScaleVec(end_tangent, 1.0 / 3.0),
      b,
  };
  controls->insert(controls->end(), section_controls.begin() + (include_start ? 0 : 1), section_controls.end());
  const std::size_t segments = patch_segment_count(a, start_tangent, b, end_tangent, extra_turn_rad);
  for (std::size_t index = include_start ? 0 : 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / static_cast<double>(segments);
    samples->push_back(cubic_hermite(a, start_tangent, b, end_tangent, t));
  }
}

void append_patch_section(const Vec3d& a, const Vec3d& start_direction, const Vec3d& b,
                          const Vec3d& end_direction, bool include_start, std::vector<Vec3d>* controls,
                          std::vector<Vec3d>* samples, double extra_turn_rad = 0.0) {
  const double control_distance = cubic_control_distance(a, start_direction, b, end_direction);
  const Vec3d start_tangent = ScaleVec(safe_unit(start_direction, b - a), control_distance * 3.0);
  const Vec3d end_tangent = ScaleVec(safe_unit(end_direction, b - a), control_distance * 3.0);
  append_cubic_section(a, start_tangent, b, end_tangent, include_start, controls, samples, extra_turn_rad);
}

const Pole* pole_for_saved_node(const CoreState& state, ObjectId node_id) {
  const SavedBackboneNode* node = state.view().backbone_node(node_id);
  if (node == nullptr || node->pole_id == kInvalidObjectId) {
    return nullptr;
  }
  return state.view().poles().find(node->pole_id);
}

struct InlineChoice {
  double along = 0.0;
  double pick = 0.0;
};

// Whether a span carries a line fitting, and the draws that place it. Keyed on
// where the span runs, never on an id, so a rebuild puts the fitting back in the
// same place. The world layer makes one stretch of road carry its closures
// differently from the next.
std::optional<InlineChoice> inline_choice(const CoreState& state, const BundleTemplate& bundle, const Vec3d& place) {
  const auto& settings = state.view().variation_settings();
  const auto flow = static_cast<std::uint64_t>(bundle.id);
  // A splice is where one reel ran out, so most spans have none.
  if (bundle.category != ConnectionCategory::kHighVoltage && DrawAt(settings, place, flow) > 0.0) return std::nullopt;
  std::uint64_t local = flow;
  for (const double component : {place.x, place.y, place.z})
    local = support::hash_combine(local, std::bit_cast<std::uint64_t>(component));
  return InlineChoice{DrawAt(settings, place, local), DrawAt(settings, place, hash_combine(local, 1))};
}

// An enclosure hangs right beside its pole, which leaves no room for spare cable.
bool enclosure_hangs_at(const CoreState& state, const curve_endpoint_ref& endpoint, const DetailCurve& curve) {
  const BundleTemplate& bundle = state.view().bundle_templates().at(endpoint.bundle_template_id);
  const SavedBackboneEdge* edge = state.view().backbone_edge(endpoint.edge_id);
  if (bundle.inline_distance_m <= 0.0 || bundle.inline_assembly_id == kInvalidModelAssemblyTemplateId ||
      !bundle.span_visual_assembly.support_path_enabled || edge == nullptr) return false;
  const auto choice = inline_choice(state, bundle, curve.EvaluatePosition(0.5));
  if (!choice) return false;
  const bool here = pole_for_saved_node(state, endpoint.node_id) != nullptr;
  const bool there = pole_for_saved_node(state, edge->node_a == endpoint.node_id ? edge->node_b : edge->node_a) != nullptr;
  return inline_sits_at_end(choice->along, endpoint.is_start ? here : there, endpoint.is_start ? there : here) != endpoint.is_start;
}

// How far out along its span a cable leaves the messenger. Each side of each
// pole was tied off by eye. Round a corner it may cut inside only so far, or it
// would run through the pole.
double crossing_reach(const CoreState& state, const curve_endpoint_ref& endpoint, const DetailCurve& curve,
                      std::uint64_t cable, double turn_rad) {
  constexpr double kUsualReachM = 0.4;
  constexpr double kReachSpreadM = 0.3;
  constexpr double kMostCornerCutM = 0.2;
  const double draw = DrawAt(state.view().variation_settings(), curve.EvaluatePosition(0.5),
                             hash_combine(cable, endpoint.is_start ? 1 : 2));
  const double slack_m = template_connection_slack(state, endpoint.bundle_template_id);
  const double reach =
      kNodePatchHorizontalLengthM +
      (slack_m > kLengthToleranceM && !enclosure_hangs_at(state, endpoint, curve) ? kUsualReachM + kReachSpreadM * draw : 0.0);
  const double cut = std::tan(turn_rad * 0.25);
  const double corner = cut * reach <= kMostCornerCutM ? reach : std::max(kNodePatchHorizontalLengthM, kMostCornerCutM / cut);
  return std::min(corner, endpoint.span_length_m * kNodePatchMaxSpanFraction);
}

void copy_span_appearance(const CoreState& state, ObjectId span_id, VisualCurvePart* part) {
  if (part == nullptr) {
    return;
  }
  const SpanRenderCacheEntry appearance = render(state, span_id, {});
  part->wire_radius_m = appearance.wire_radius_m;
  part->color_rgba = appearance.color_rgba;
  part->material_style = appearance.material_style;
}

std::uint64_t span_source_version(const CoreState& state, ObjectId span_id);

Vec3d socket_direction_world(const Transformd& part_world, Vec3d local_direction) {
  const Vec3d scaled{
      local_direction.x * part_world.scale.x,
      local_direction.y * part_world.scale.y,
      local_direction.z * part_world.scale.z,
  };
  Vec3d out = RotateEulerXYZDeg(scaled, part_world.rotation_euler_deg);
  if (!Normalize(&out)) {
    out = WorldForward();
  }
  return out;
}

// How far a lead keeps heading the way its socket points before it bends.
constexpr double kLeadHandleM = 0.6;

// A device's cable runs down and away from the pole, so its line upwards points
// into the shaft. The cable coming down to meet it can only follow the surface.
Vec3d clear_of_shaft(const Vec3d& out, const Vec3d& at, const PoleFrame& frame, double clearance) {
  const Vec3d delta = at - frame.origin;
  const Vec3d across = delta - ScaleVec(frame.up, Dot(delta, frame.up));
  const Vec3d outward = safe_unit(across, frame.forward);
  const double inward_room = std::max(0.0, Length(across) - clearance) / kLeadHandleM;
  const double into_shaft = std::min(0.0, Dot(out, outward) + inward_room);
  return into_shaft < 0.0 ? safe_unit(out - ScaleVec(outward, into_shaft), frame.up) : out;
}

// Points close together where the cable bends and far apart where it runs straight.
void append_as_bent(const std::vector<Vec3d>& fine, std::vector<Vec3d>* points) {
  constexpr double kMostTurnRad = 0.14;
  double turned = 0.0;
  double run = 0.0;
  for (std::size_t i = 1; i < fine.size(); ++i) {
    run += Length(fine[i] - fine[i - 1]);
    if (i + 1 < fine.size()) {
      const Vec3d in = fine[i] - fine[i - 1];
      const double turn = std::acos(std::clamp(Dot(safe_unit(in, WorldUp()), safe_unit(fine[i + 1] - fine[i], in)), -1.0, 1.0));
      turned += turn;
      if (turned < kMostTurnRad && run < 2.0 * kPatchMetersPerSegment) continue;
    }
    points->push_back(fine[i]);
    turned = run = 0.0;
  }
}

// Draw the free section as one bend, coming in from arrival if given. When its projection crosses the
// shaft, bend it round close to the shaft instead, leaving and arriving the same way.
void append_lead_section(const Vec3d& end, const Vec3d& control, const PoleFrame& frame,
                         double clearance, std::vector<Vec3d>* points,
                         const std::optional<Vec3d>& arrival = std::nullopt) {
  constexpr int kFine = 64;
  const Vec3d start = points->back();
  const auto radial = [&](const Vec3d& point) {
    const Vec3d delta = point - frame.origin;
    return delta - ScaleVec(frame.up, Dot(delta, frame.up));
  };
  const Vec3d a = radial(start);
  const Vec3d b = radial(end);
  // A socket on a fitting can sit closer than the nominal shaft envelope.
  const double radius = std::min({clearance, Length(a), Length(b)});
  const Vec3d out_of_start = ScaleVec(start, 1.0 / 3.0) + ScaleVec(control, 2.0 / 3.0);
  const Vec3d into_end = arrival.value_or(ScaleVec(end, 1.0 / 3.0) + ScaleVec(control, 2.0 / 3.0));
  std::vector<Vec3d> fine{start};
  const auto draw = [&](const Vec3d& from, const Vec3d& leaving, const Vec3d& entering, const Vec3d& to) {
    for (int i = 1; i <= kFine; ++i) {
      const double t = static_cast<double>(i) / kFine;
      const double u = 1.0 - t;
      fine.push_back(ScaleVec(from, u * u * u) + ScaleVec(leaving, 3.0 * t * u * u) +
                     ScaleVec(entering, 3.0 * t * t * u) + ScaleVec(to, t * t * t));
    }
  };
  draw(start, out_of_start, into_end, end);
  bool crosses = false;
  for (std::size_t i = 1; i < fine.size(); ++i) {
    crosses |= DistanceSquaredToSegment({}, radial(fine[i - 1]), radial(fine[i])) <
               radius * radius - kLengthSquaredToleranceM2;
  }
  if (!crosses) {
    append_as_bent(fine, points);
    return;
  }

  // It climbs half the way along the shaft before it goes round, or it would
  // have to turn sideways as soon as it left the device.
  constexpr double kClimbBefore = 0.5;
  const double angle = std::atan2(Dot(Cross(a, b), frame.up), Dot(a, b));
  const Vec3d x = safe_unit(a, frame.forward);
  const Vec3d y = Cross(frame.up, x);
  const double half = angle * 0.5;
  const Vec3d outward = ScaleVec(x, std::cos(half)) + ScaleVec(y, std::sin(half));
  // A chord spanning half of either side still clears the shaft from here.
  const Vec3d beside = ScaleVec(outward, clearance / std::cos(half * 0.5));
  const double fall = Dot(end - start, frame.up);
  const Vec3d turn = frame.origin + ScaleVec(frame.up, Dot(start - frame.origin, frame.up) + fall * kClimbBefore) + beside;
  Vec3d along = safe_unit(turn - start, frame.up) + safe_unit(end - turn, frame.up);
  along = safe_unit(along - ScaleVec(outward, Dot(along, outward)), frame.up);
  constexpr double kHandle = 0.4;
  const auto capped = [&](const Vec3d& handle, double most) {
    const double length = Length(handle);
    return length > most ? ScaleVec(handle, most / length) : handle;
  };
  const double first = Length(turn - start) * kHandle;
  const double second = Length(end - turn) * kHandle;
  fine.assign(1, start);
  draw(start, start + ScaleVec(safe_unit(control - start, frame.up), first), turn - ScaleVec(along, first), turn);
  draw(turn, turn + ScaleVec(along, second), end + capped(into_end - end, second), end);
  for (std::size_t i = 1; i + 1 < fine.size(); ++i) {
    const Vec3d r = radial(fine[i]);
    if (const double off = Length(r); off < radius) fine[i] = fine[i] + ScaleVec(safe_unit(r, outward), radius - off);
  }
  append_as_bent(fine, points);
}

std::vector<Vec3d> local_decoration_samples(const Vec3d& tap, const Vec3d& socket,
                                            const Vec3d& socket_out, const PoleFrame& frame,
                                            double clearance, const std::optional<Vec3d>& support,
                                            const std::optional<Vec3d>& branch_out,
                                            const std::optional<Vec3d>& bend, const CableTemplate& cable) {
  const double tip_length = std::min(0.035, Length(support.value_or(socket) - tap) * 0.15);
  const Vec3d tip = branch_out ? tap + ScaleVec(*branch_out, tip_length) : tap;
  const Vec3d first_anchor = support.value_or(tip);
  const double reach = Length(first_anchor - socket);
  // Its gland holds the cable straight for the first couple of centimetres.
  const Vec3d exit = socket + ScaleVec(socket_out, std::min(std::clamp(reach * 0.1, 0.02, 0.12), reach * 0.25));
  std::vector<Vec3d> points{socket, exit};
  // The tap lets the wire go alongside the line, so it comes away in a curve.
  const std::optional<Vec3d> arrival =
      branch_out && !support ? std::optional(tip + ScaleVec(*branch_out, std::min(0.45, reach * 0.4))) : std::nullopt;
  append_lead_section(first_anchor, bend.value_or(exit + ScaleVec(socket_out, std::min(kLeadHandleM, reach * 0.6))),
                      frame, clearance, &points, arrival);
  if (support) {
    const double distance = Length(tip - *support);
    const Vec3d from_support = safe_unit(points.back() - points[points.size() - 2], socket_out);
    const Vec3d into_tip = branch_out ? ScaleVec(*branch_out, -1) : safe_unit(tip - *support, from_support);
    const Vec3d bow = ScaleVec(frame.up, -std::min(cable.connection_slack_m, distance * 0.25));
    auto free_lead = connection_bend(*support, from_support, tip, into_tip, cable, bow);
    clear_pole_shaft(free_lead, frame, clearance);
    points.insert(points.end(), free_lead.begin() + 1, free_lead.end());
  }
  if (branch_out) points.push_back(tap);
  std::reverse(points.begin(), points.end());
  return points;
}

struct tap_side {
  const curve_endpoint_ref* endpoint;
  path_sample tap;
  double room_m;
  double line_radius_m;
};

struct shared_outlet {
  ModelAssemblyTemplateId assembly_id;
  std::uint32_t device_part_id;
  Vec3d position;
  Vec3d direction;
  double shared_length;
  std::size_t first_lead;
  std::size_t count;
  std::string key;
};

LineFitting fitting_for(const CoreState& state, ModelAssemblyTemplateId id, double draw = -1.0) {
  const auto& assemblies = state.view().model_assembly_templates();
  const auto it = assemblies.find(id);
  if (it == assemblies.end() || it->second.parts.empty()) return {};
  const double count = static_cast<double>(it->second.parts.size());
  return line_fitting(it->second, static_cast<std::size_t>(std::min(count - 1.0, count * (0.5 + 0.5 * draw))));
}

using node_taps = std::unordered_map<ObjectId, tap_side>;

struct placed_tap {
  VisualModelInstance model{};
  Vec3d start{};
  Vec3d outlet{};
  Vec3d outward{};
};

// The branch sets out inside the line it taps and passes through the fitting, so
// wires of different gauge never meet end on in the open.
placed_tap place_tap(const LineFitting& tap, const Vec3d& at, const Vec3d& axis, const Vec3d& toward,
                     double line_radius_m, double branch_radius_m, std::string key) {
  placed_tap out{place_line_model(*tap.part, at, axis, toward, std::move(key))};
  const double apart = std::hypot(tap.outlet->local_position.y, tap.outlet->local_position.z);
  const double grown = std::max(1.0, (line_radius_m + branch_radius_m) / std::max(apart, kLengthToleranceM));
  out.model.world_transform.scale = {1.0, grown, grown};
  out.start = transform_mount_point(out.model.world_transform, tap.entry->local_position);
  out.outlet = transform_mount_point(out.model.world_transform, tap.outlet->local_position);
  out.outward = socket_direction_world(out.model.world_transform, tap.outlet->local_direction);
  return out;
}

void append_pole_decoration_curves_for_node(const CoreState& state,
                                            ObjectId node_id,
                                            const Pole* pole,
                                            const PoleDecorationPlacement& decoration,
                                            const node_taps& taps,
                                            const VisualModelInstanceCache& model_instances,
                                            const ModelPoleScope* scope,
                                            RowLeadSupportScratch* scratch,
                                            VisualCurvePartCache* out) {
  const ModelAssemblyTemplate& assembly = state.view().model_assembly_templates().at(decoration.assembly_id);

  const PoleFrame frame =
      BuildPoleFrame(pole->world_transform, decoration.root.rotation_euler_deg.z);
  const std::vector<decoration_socket_ref> sockets = decoration_sockets(assembly);
  if (sockets.empty()) {
    return;
  }
  std::unordered_map<ConnectionCategory, std::vector<const tap_side*>> carriers;
  for (const auto& [span_id, side] : taps) {
    const curve_endpoint_ref& endpoint = *side.endpoint;
    // Count a paired carrier once, keeping the lane order on the earlier side
    // even when the saved continuity reverses lane order on the other edge.
    if (const auto peer = taps.find(endpoint.continuation_span_id);
        peer != taps.end() && peer->second.endpoint->edge_bundle_id < endpoint.edge_bundle_id) {
      continue;
    }
    carriers[state.view().bundle_templates().at(endpoint.bundle_template_id).category].push_back(&side);
  }
  for (auto& [category, sides] : carriers) {
    std::sort(sides.begin(), sides.end(), [&](const tap_side* a, const tap_side* b) {
      const auto& [first, second] = decoration.turned ? std::pair{b, a} : std::pair{a, b};
      return std::tie(first->endpoint->lane_index, a->endpoint->edge_bundle_id) <
             std::tie(second->endpoint->lane_index, b->endpoint->edge_bundle_id);
    });
  }

  std::vector<shared_outlet> outlets;
  // One device's leads all come off the same side of the pole, turned one way.
  struct led_way {
    ObjectId edge_id = kInvalidObjectId;
    Vec3d axis{};
  };
  std::unordered_map<ConnectionCategory, led_way> led;
  for (const decoration_socket_ref& socket_ref : sockets) {
    const auto endpoints_it = carriers.find(socket_ref.category);
    if (endpoints_it == carriers.end() ||
        socket_ref.index >= endpoints_it->second.size()) {
      continue;
    }
    if (socket_ref.part->fit_mode != ModelFitMode::kRigid) {
      out->diagnostics.push_back({node_id, kInvalidObjectId, kInvalidBundleTemplateId, socket_ref.index,
                                  "pole decoration connect socket requires a rigid part"});
      continue;
    }
    const tap_side* side = endpoints_it->second[socket_ref.index];
    const Transformd part_world =
        compose_mount_transform(decoration.root, socket_ref.part->local_transform);
    const Vec3d socket_world = transform_mount_point(part_world, socket_ref.socket->local_position);
    const auto peer = taps.find(side->endpoint->continuation_span_id);
    const auto first = led.find(socket_ref.category);
    if (peer != taps.end() &&
        (first != led.end() ? peer->second.endpoint->edge_id == first->second.edge_id
                            : DistanceSquared(socket_world, peer->second.tap.point) <
                                  DistanceSquared(socket_world, side->tap.point))) {
      side = &peer->second;
    }
    const curve_endpoint_ref& target = *side->endpoint;
    std::uint64_t seed = hash_combine(0, static_cast<std::uint64_t>(node_id));
    seed = hash_combine(seed, static_cast<std::uint64_t>(assembly.id));
    seed = hash_combine(seed, static_cast<std::uint64_t>(socket_ref.part->part_id));
    seed = hash_combine(seed, static_cast<std::uint64_t>(socket_ref.ordinal));

    VisualCurvePart part{};
    part.kind = VisualCurvePartKind::kSupplemental;
    part.supplemental_kind = VisualSupplementalKind::kLocalDecoration;
    part.source_node_id = node_id;
    part.source_edge_id = target.edge_id;
    part.source_span_id = target.section_key.logical_span_id;
    part.source_bundle_id = target.bundle_id;
    part.bundle_template_id = target.bundle_template_id;
    part.lane_index = target.lane_index;
    part.has_section_key = true;
    part.section_key = target.section_key;
    part.section_key.rule_owner_id = assembly.id;
    part.section_key.rule_id = static_cast<CableSectionRuleId>(socket_ref.ordinal + 1);
    part.section_key.instance_index = socket_ref.index;
    add_unique_incident(target.edge_id, &part.incident_edge_ids);
    part.boundary_a = side->tap.point;
    part.boundary_b = socket_world;
    part.tangent_a = target.is_start ? side->tap.tangent : ScaleVec(side->tap.tangent, -1.0);
    copy_span_appearance(state, target.section_key.logical_span_id, &part);
    if (socket_ref.socket->cable_radius_m > 0.0) {
      part.wire_radius_m = socket_ref.socket->cable_radius_m;
      part.color_rgba = socket_ref.socket->cable_rgba;
    }
    part.source_version = hash_combine(span_source_version(state, target.section_key.logical_span_id), seed);
    std::optional<Vec3d> support{};
    const Port* target_port = state.view().ports().find(target.port_id);
    if (target_port != nullptr) {
      const EditResult<std::optional<Vec3d>> resolved =
          resolve_row_lead_support(state, *target_port, socket_ref.socket->name, model_instances,
                                   scope, *scratch);
      if (!resolved.ok) {
        out->diagnostics.push_back({node_id, target.port_id, target.bundle_template_id,
                                    socket_ref.index, resolved.error});
        continue;
      }
      support = resolved.value;
    }
    const double height = Dot(socket_world - frame.origin, frame.up);
    const double clearance = state.view().pole_radius_at_height_m(*pole, height) + part.wire_radius_m;
    const Vec3d socket_out = clear_of_shaft(
        socket_direction_world(part_world, socket_ref.socket->local_direction), socket_world, frame, clearance);
    part.tangent_b = ScaleVec(socket_out, -1.0);
    const auto& bundle = state.view().bundle_templates().at(target.bundle_template_id);
    const LineFitting tap = fitting_for(state, bundle.tap_assembly_id);
    const std::string key = "lead:" + std::to_string(node_id) + ":" + std::to_string(assembly.id) +
                            ":" + std::to_string(socket_ref.part->part_id) + ":" + socket_ref.socket->name;
    std::optional<Vec3d> branch_out;
    std::optional<Vec3d> set_out;
    if (tap.outlet && side->room_m >= std::max(tap.before_m(), tap.after_m())) {
      const Vec3d toward = support.value_or(socket_world) - side->tap.point;
      Vec3d axis = part.tangent_a;
      if (Dot(first != led.end() ? first->second.axis : toward, axis) < 0.0) axis = ScaleVec(axis, -1);
      led.emplace(socket_ref.category, led_way{target.edge_id, axis});
      placed_tap joint = place_tap(tap, side->tap.point, axis, toward, side->line_radius_m, part.wire_radius_m, key + ":tap");
      part.boundary_a = joint.outlet;
      branch_out = joint.outward;
      set_out = joint.start;
      part.fittings.push_back(std::move(joint.model));
    }
    std::optional<Vec3d> bend;
    const auto guide = std::find_if(socket_ref.part->sockets.begin(), socket_ref.part->sockets.end(),
        [&](const ModelAssemblySocket& s) { return s.name == "bend_" + socket_ref.socket->name; });
    if (guide != socket_ref.part->sockets.end()) bend = transform_mount_point(part_world, guide->local_position);
    part.samples = local_decoration_samples(part.boundary_a, socket_world, socket_out, frame,
                                            clearance, support, branch_out, bend,
                                            state.view().cable_templates().at(bundle.cable_template_id));
    if (set_out) {
      part.tangent_a = safe_unit(part.boundary_a - *set_out, *branch_out);
      part.boundary_a = *set_out;
      part.samples.insert(part.samples.begin(), *set_out);
    }
    part.bounds = curve_part_bounds(part.samples);
    if (part.samples.size() >= 2 && finite_point(part.samples.front()) &&
        finite_point(part.samples.back())) {
      if (bundle.outlet_binding_assembly_id != kInvalidModelAssemblyTemplateId) {
        const double length = Length(part.samples[part.samples.size() - 2] - socket_world);
        const auto group = std::find_if(outlets.begin(), outlets.end(), [&](const shared_outlet& g) {
          return g.assembly_id == bundle.outlet_binding_assembly_id && g.device_part_id == socket_ref.part->part_id &&
                 DistanceSquared(g.position, socket_world) <= kLengthSquaredToleranceM2 &&
                 Dot(g.direction, socket_out) >= 1.0 - kUnitlessTolerance;
        });
        if (group == outlets.end()) {
          outlets.push_back({bundle.outlet_binding_assembly_id, socket_ref.part->part_id, socket_world,
                             socket_out, length, out->parts.size(), 1, key});
        } else {
          ++group->count;
          group->shared_length = std::min(group->shared_length, length);
        }
      }
      out->parts.push_back(std::move(part));
    }
  }
  for (const auto& group : outlets) {
    if (group.count < 2) continue;
    const auto fit = fitting_for(state, group.assembly_id);
    if (!fit.part || fit.before_m() + fit.after_m() > group.shared_length) continue;
    const Vec3d position = group.position + ScaleVec(group.direction, group.shared_length - fit.after_m());
    out->parts[group.first_lead].fittings.push_back(
        place_line_model(*fit.part, position, group.direction, frame.up, group.key + ":binding"));
  }
}

void append_pole_decoration_curves(const CoreState& state,
                                   const std::vector<curve_endpoint_ref>& endpoints,
                                   const std::unordered_set<ObjectId>& scoped_nodes,
                                   const VisualModelInstanceCache& model_instances,
                                   VisualCurvePartCache* out) {
  RowLeadSupportScratch scratch{};
  ModelPoleScope poles{};
  for (const ObjectId node_id : scoped_nodes) {
    if (const Pole* pole = pole_for_saved_node(state, node_id)) poles.insert(pole->id);
  }
  std::unordered_map<ObjectId, std::size_t> bodies;
  for (std::size_t i = 0; i < out->parts.size(); ++i) {
    const VisualCurvePart& part = out->parts[i];
    if (part.kind == VisualCurvePartKind::kEdgeBody && part.has_section_key && part.section_key.is_base()) {
      bodies.emplace(part.source_span_id, i);
    }
  }
  std::map<ObjectId, node_taps> by_node;
  for (const curve_endpoint_ref& endpoint : endpoints) {
    if (!endpoint.section_key.is_base() || endpoint.node_id == kInvalidObjectId ||
        (!scoped_nodes.empty() && !scoped_nodes.contains(endpoint.node_id))) continue;
    const ObjectId span_id = endpoint.section_key.logical_span_id;
    const auto body = bodies.find(span_id);
    if (body == bodies.end()) continue;
    const auto& samples = out->parts[body->second].samples;
    const double length = PolylineLength(samples);
    const auto& tap_bundle = state.view().bundle_templates().at(endpoint.bundle_template_id);
    const double grip = endpoint.grip_distance_m.value_or(0.0);
    const double inset = std::clamp(tap_bundle.tap_inset_m, grip, std::max(grip, length * 0.25));
    const double room = inset - grip;
    const path_sample tap = sample_at_distance(samples, endpoint.is_start ? inset : length - inset);
    by_node[endpoint.node_id].emplace(span_id, tap_side{&endpoint, tap, room, out->parts[body->second].wire_radius_m});
  }
  for (const auto& [node_id, taps] : by_node) {
    const Pole* pole = pole_for_saved_node(state, node_id);
    if (pole == nullptr) continue;
    const auto placed = model_instances.pole_decorations.find(pole->id);
    if (placed == model_instances.pole_decorations.end()) continue;
    for (const PoleDecorationPlacement& decoration : placed->second) {
      append_pole_decoration_curves_for_node(state, node_id, pole, decoration, taps, model_instances,
                                             poles.empty() ? nullptr : &poles, &scratch, out);
    }
  }
}

Vec3d run_between(const CoreState& state, const SavedBackboneEdge& edge, ObjectId from) {
  const SavedBackboneNode* start = state.view().backbone_node(from);
  const SavedBackboneNode* end = state.view().backbone_node(edge.node_a == from ? edge.node_b : edge.node_a);
  return start == nullptr || end == nullptr ? Vec3d{} : end->position - start->position;
}

// Distance on one already-bound visible curve. The projection never selects a span or a member.
double distance_on_path(const std::vector<Vec3d>& points, const Vec3d& position) {
  double distance = 0.0;
  double best = std::numeric_limits<double>::infinity();
  double along = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const Vec3d delta = points[i] - points[i - 1];
    const double length = Length(delta);
    if (length <= kLengthToleranceM) continue;
    const double t = std::clamp(Dot(position - points[i - 1], delta) / (length * length), 0.0, 1.0);
    const double gap = DistanceSquared(position, points[i - 1] + ScaleVec(delta, t));
    if (gap < best) {
      best = gap;
      along = distance + t * length;
    }
    distance += length;
  }
  return along;
}

struct branch_paths {
  VisualCurvePart* support = nullptr;
  VisualCurvePart* helix = nullptr;
  std::map<std::size_t, VisualCurvePart*> bodies{};
  std::vector<VisualCurvePart*> leads{};

  // A branch may carry more cables than the line it taps; the rest share.
  const VisualCurvePart* feeder(std::size_t member) const {
    const auto found = bodies.empty() ? bodies.end() : bodies.find(member % bodies.size());
    return found == bodies.end() ? nullptr : found->second;
  }
};

// Splice the end of an already sampled path, retaining every sample beyond the cut.
void splice_path_end(VisualCurvePart& path, bool start, double cut, const ModelAssemblySocket* outlet,
                     const Transformd& mount) {
  auto& points = path.samples;
  if (!start) std::reverse(points.begin(), points.end());
  const auto anchor = sample_at_distance(points, cut);
  std::size_t i = 1;
  double distance = 0;
  while (i < points.size()) {
    distance += Length(points[i] - points[i - 1]);
    if (distance > cut + kLengthToleranceM) break;
    ++i;
  }
  std::vector<Vec3d> samples, controls;
  if (outlet) {
    append_patch_section(transform_mount_point(mount, outlet->local_position),
                         socket_direction_world(mount, outlet->local_direction),
                         anchor.point, anchor.tangent, true, &controls, &samples);
  } else {
    samples.push_back(anchor.point);
  }
  samples.insert(samples.end(), points.begin() + i, points.end());
  if (!start) std::reverse(samples.begin(), samples.end());
  points = std::move(samples);
  path.boundary_a = points.front();
  path.boundary_b = points.back();
  path.tangent_a = safe_unit(points[1] - points.front(), path.tangent_a);
  path.tangent_b = safe_unit(points[points.size() - 2] - points.back(), path.tangent_b);
  path.bounds = curve_part_bounds(points);
}

using Takeoffs = std::unordered_map<ObjectId, std::vector<Vec3d>>;

void set_path(VisualCurvePart &part, std::vector<Vec3d> points) {
  part.bezier_control_points.clear();
  part.samples = std::move(points);
  part.boundary_a = part.samples.front();
  part.boundary_b = part.samples.back();
  part.tangent_a = safe_unit(part.samples[1] - part.boundary_a, part.tangent_a);
  part.tangent_b = safe_unit(part.samples[part.samples.size() - 2] - part.boundary_b, part.tangent_b);
  part.bounds = curve_part_bounds(part.samples);
}

// A lead ends the way its body goes on, whatever its last sample says.
void set_lead_path(VisualCurvePart& lead, std::vector<Vec3d> points, const Vec3d& onward) {
  set_path(lead, std::move(points));
  lead.tangent_b = onward;
}

// A line carrying branches is dragged toward them: straight from each end to
// the tap, so what already met it at the poles still does.
struct line_pull {
  Vec3d start{};
  Vec3d end{};
  Vec3d start_shift{};
  Vec3d end_shift{};
  struct tap {
    double at = 0.0;
    Vec3d by{};
  };
  std::vector<tap> taps{};

  double at(const Vec3d& point) const {
    const Vec3d chord = end - start;
    return std::clamp(Dot(point - start, chord) / std::max(LengthSquared(chord), kLengthSquaredToleranceM2), 0.0, 1.0);
  }
  Vec3d shift(const Vec3d& point) const {
    const double t = at(point);
    // Even along its length: a taut line that is moved at one end stays straight.
    Vec3d by = ScaleVec(start_shift, 1.0 - t) + ScaleVec(end_shift, t);
    for (const tap& held : taps) by = by + ScaleVec(held.by, t < held.at ? t / held.at : (1.0 - t) / (1.0 - held.at));
    return by;
  }
};

line_pull line_of(const branch_paths& paths) {
  const VisualCurvePart* line = paths.bodies.empty() ? paths.support : paths.bodies.begin()->second;
  if (line == nullptr || line->samples.size() < 2) return {};
  return {line->samples.front(), line->samples.back()};
}

// The support a branch leads to, as what is drawn of it stops short of there once it runs on.
Vec3d far_support(const CoreState& state, const curve_endpoint_ref& from) {
  const SavedBackboneNode* near = state.view().backbone_node(from.node_id);
  const SavedBackboneEdge* edge = state.view().backbone_edge(from.edge_id);
  return near == nullptr || edge == nullptr ? from.point : near->position + run_between(state, *edge, from.node_id);
}

void add_tap(const VariationSettings& settings, const source_lead_spec& spec, const Vec3d& far, line_pull& carrier) {
  constexpr double kPullPerLength = 0.06;
  constexpr double kPullSpread = 0.7;
  const double at = carrier.at(spec.source_point);
  const Vec3d chord = carrier.end - carrier.start;
  Vec3d axis = chord;
  Vec3d toward = far - spec.source_point;
  if (at <= 0.0 || at >= 1.0 || !Normalize(&axis) || !Normalize(&toward)) return;
  toward = toward - ScaleVec(axis, Dot(toward, axis));
  toward.z = 0.0;
  const double give = kPullPerLength * std::min(at, 1.0 - at) * Length(chord) *
                      ScaleFromDraw(DrawAt(settings, spec.source_point, 0x50554C4Cull), kPullSpread);
  carrier.taps.push_back({at, ScaleVec(toward, give)});
}

void shift_path(VisualCurvePart& path, const line_pull& pull) {
  for (Vec3d& point : path.samples) point = point + pull.shift(point);
  set_path(path, std::move(path.samples));
}

// Where a branch meets the line it taps, once that line has been pulled. Each
// cable was tapped where the ladder stood that day, not all on one plumb line.
path_sample moved_tap(const std::vector<Vec3d>& line, const line_pull& pull, const Vec3d& tap, double along_m) {
  return sample_at_distance(line, distance_on_path(line, tap + pull.shift(tap)) + along_m);
}

class branch_tension {
public:
  branch_tension(const CoreState& state, std::vector<source_lead_spec>& specs,
                 std::unordered_map<ObjectId, branch_paths>& paths)
      : state_(state), paths_(paths) {
    for (auto& [span_id, held] : paths) pulls_.emplace(span_id, line_of(held));
    for (auto& spec : specs) {
      const ObjectId span_id = spec.endpoint.section_key.logical_span_id;
      if (!spec.endpoint.section_key.is_base() || !paths.contains(span_id) || !paths.contains(spec.source_span_id)) continue;
      add_tap(state.view().variation_settings(), spec, far_support(state, spec.endpoint), pulls_.at(spec.source_span_id));
      taps_of_[span_id].push_back(&spec);
    }
    for (const auto& [span_id, held] : paths) settle(span_id);
  }

private:
  // A line stands where its own carriers leave it, so they settle first.
  void settle(ObjectId span_id) {
    if (!settled_.insert(span_id).second) return;
    branch_paths& branch = paths_.at(span_id);
    line_pull& pull = pulls_.at(span_id);
    std::vector<std::pair<source_lead_spec*, double>> moved;
    if (const auto held = taps_of_.find(span_id); held != taps_of_.end()) {
      for (source_lead_spec* spec : held->second) {
        settle(spec->source_span_id);
        moved.emplace_back(spec, meet(*spec, pull));
      }
    }
    for (VisualCurvePart* path : {branch.support, branch.helix}) {
      if (path != nullptr) shift_path(*path, pull);
    }
    for (auto& [member, body] : branch.bodies) shift_path(*body, pull);
    for (const auto& [spec, along_m] : moved) move_leads(*spec, along_m, branch, pull);
  }

  double meet(source_lead_spec& spec, line_pull& pull) {
    const branch_paths& source = paths_.at(spec.source_span_id);
    const VisualCurvePart* line = source.support != nullptr ? source.support : source.feeder(0);
    if (line == nullptr) return 0.0;
    const double aimed = distance_on_path(line->samples, spec.source_point);
    const double room = std::min(aimed, PolylineLength(line->samples) - aimed);
    const bool start = spec.endpoint.is_start;
    const double along_m = std::min(0.45, room * 0.25) *
        DrawAt(state_.view().variation_settings(), far_support(state_, spec.endpoint),
               cable_key(state_, spec.endpoint.bundle_id, spec.endpoint.lane_index) + spec.endpoint.bundle_template_id);
    const Vec3d by =
        moved_tap(line->samples, pulls_.at(spec.source_span_id), spec.source_point, along_m).point - spec.source_point;
    (start ? pull.start_shift : pull.end_shift) = by;
    spec.source_point = spec.source_point + by;
    return along_m;
  }

  void move_leads(const source_lead_spec& spec, double along_m, const branch_paths& branch, const line_pull& pull) {
    const Vec3d by = spec.endpoint.is_start ? pull.start_shift : pull.end_shift;
    const branch_paths& source = paths_.at(spec.source_span_id);
    for (VisualCurvePart* lead : branch.leads) {
      if (lead->source_node_id != spec.endpoint.node_id || lead->samples.size() < 2) continue;
      const VisualCurvePart* feeder = source.feeder(lead->section_key.instance_index);
      path_sample tap{lead->boundary_a + by, lead->tangent_a};
      if (feeder != nullptr) {
        tap = moved_tap(feeder->samples, pulls_.at(spec.source_span_id), lead->boundary_a, along_m);
        if (Dot(tap.tangent, lead->tangent_a) < 0.0) tap.tangent = ScaleVec(tap.tangent, -1.0);
      }
      const auto body = branch.bodies.find(lead->section_key.instance_index);
      const Vec3d onward = body == branch.bodies.end() ? lead->tangent_b
                           : spec.endpoint.is_start    ? body->second->tangent_a
                                                       : body->second->tangent_b;
      std::vector<Vec3d> points;
      std::vector<Vec3d> controls;
      append_patch_section(tap.point, tap.tangent, lead->boundary_b + by, onward, true, &controls, &points);
      if (points.size() < 2) continue;
      set_lead_path(*lead, std::move(points), onward);
      lead->tangent_a = tap.tangent;
      lead->attachment_point = lead->boundary_a;
    }
  }

  const CoreState& state_;
  std::unordered_map<ObjectId, branch_paths>& paths_;
  std::unordered_map<ObjectId, line_pull> pulls_{};
  std::unordered_map<ObjectId, std::vector<source_lead_spec*>> taps_of_{};
  std::unordered_set<ObjectId> settled_{};
};

// With no messenger to clamp, each conductor is joined to the one it feeds from.
void join_leads_at_taps(const LineFitting& tap, const curve_endpoint_ref& endpoint, const branch_paths& source,
                        branch_paths& branch) {
  if (!tap.outlet) return;
  for (VisualCurvePart* lead : branch.leads) {
    if (lead->source_node_id != endpoint.node_id || lead->samples.size() < 2) continue;
    const VisualCurvePart* feeder = source.feeder(lead->section_key.instance_index);
    if (feeder == nullptr) continue;
    const double length = PolylineLength(feeder->samples);
    const double along = distance_on_path(feeder->samples, lead->boundary_a);
    if (std::min(along, length - along) < std::max(tap.before_m(), tap.after_m())) continue;
    const path_sample at = sample_at_distance(feeder->samples, along);
    const Vec3d axis = Dot(lead->tangent_a, at.tangent) < 0.0 ? ScaleVec(at.tangent, -1.0) : at.tangent;
    placed_tap joint = place_tap(
        tap, at.point, axis, lead->boundary_b - at.point, feeder->wire_radius_m, lead->wire_radius_m,
        "tap:" + std::to_string(endpoint.node_id) + ":" + std::to_string(endpoint.section_key.logical_span_id) + ":" +
            std::to_string(lead->section_key.instance_index));
    std::vector<Vec3d> samples{joint.start};
    std::vector<Vec3d> controls;
    append_patch_section(joint.outlet, joint.outward, lead->boundary_b, lead->tangent_b, true, &controls, &samples);
    if (samples.size() < 3) continue;
    set_lead_path(*lead, std::move(samples), lead->tangent_b);
    lead->fittings.push_back(std::move(joint.model));
  }
}

Takeoffs fit_midspan_branches(const CoreState& state, std::vector<source_lead_spec> specs,
                               VisualCurvePartCache& cache) {
  if (specs.empty()) return {};
  // A scoped rebuild visits the taps in another order, and sums are only equal
  // to the last bit when taken in the same one.
  std::ranges::sort(specs, {}, [](const source_lead_spec& spec) {
    return std::pair(spec.endpoint.section_key.logical_span_id, spec.endpoint.is_start);
  });
  std::unordered_map<ObjectId, branch_paths> paths;
  for (auto& part : cache.parts) {
    if (part.supplemental_kind == VisualSupplementalKind::kSupportPath) {
      paths[part.source_span_id].support = &part;
    } else if (winds_round_cable(part.supplemental_kind)) {
      paths[part.source_span_id].helix = &part;
    } else if (part.has_section_key && part.section_key.rule_owner_id == 0 && part.section_key.rule_id == 0) {
      if (part.kind == VisualCurvePartKind::kLead) paths[part.source_span_id].leads.push_back(&part);
      if (part.kind == VisualCurvePartKind::kEdgeBody) {
        paths[part.source_span_id].bodies.emplace(part.section_key.instance_index, &part);
      }
    }
  }
  const branch_tension settled(state, specs, paths);
  for (const auto& spec : specs) {
    const auto& endpoint = spec.endpoint;
    if (!endpoint.section_key.is_base()) continue;
    const auto branch_it = paths.find(endpoint.section_key.logical_span_id);
    const auto source_it = paths.find(spec.source_span_id);
    if (branch_it == paths.end() || source_it == paths.end()) continue;
    auto& branch = branch_it->second;
    const auto& source = source_it->second;
    const auto& bundle = state.view().bundle_templates().at(endpoint.bundle_template_id);
    const auto fit = fitting_for(state, bundle.support_branch_assembly_id);
    if (!fit.outlet || !branch.support || !source.support) {
      join_leads_at_taps(fitting_for(state, bundle.tap_assembly_id), endpoint, source, branch);
      continue;
    }
    if (branch.support->samples.size() < 2) continue;
    const auto& host = source.support->samples;
    const double along = distance_on_path(host, spec.source_point);
    const auto anchor = sample_at_distance(host, along);
    const double sign = Dot(anchor.tangent, spec.source_tangent) < 0.0 ? -1.0 : 1.0;
    const double room = std::min(along, PolylineLength(host) - along);
    if (room < std::max(fit.before_m(), fit.after_m())) continue;
    const Vec3d axis = ScaleVec(anchor.tangent, sign);
    const auto& support = branch.support->samples;
    const Vec3d toward = (endpoint.is_start ? support.back() : support.front()) - anchor.point;
    if (Length(toward) < Length(fit.outlet->local_position) * 2) continue;
    const std::string key = "messenger:" + std::to_string(endpoint.node_id) + ":" +
                            std::to_string(endpoint.section_key.logical_span_id);
    auto model = place_line_model(*fit.part, anchor.point, axis, toward, key);
    const double join = std::min(0.30, PolylineLength(support) * 0.25);
    const double trim = bundle.span_visual_assembly.endpoint_trim_m;
    if (branch.helix && trim + kLengthToleranceM < join) {
      const double cut = std::min(join - trim, PolylineLength(branch.helix->samples) * 0.5);
      if (cut > kLengthToleranceM) {
        splice_path_end(*branch.helix, endpoint.is_start, cut, nullptr, model.world_transform);
        auto& wrap = *branch.helix;
        const double length = PolylineLength(support);
        (endpoint.is_start ? wrap.samples.front() : wrap.samples.back()) =
            sample_at_distance(support, endpoint.is_start ? trim + cut : length - trim - cut).point;
        set_path(wrap, std::move(wrap.samples));
      }
    }
    splice_path_end(*branch.support, endpoint.is_start, join, fit.outlet, model.world_transform);
    const LineFitting tap = fitting_for(state, bundle.tap_assembly_id);
    const double tap_length = tap.outlet ? tap.before_m() + tap.after_m() : 0.0;
    std::unordered_map<const VisualCurvePart*, int> taps_on;
    for (VisualCurvePart* lead : branch.leads) {
      if (lead->source_node_id != endpoint.node_id) continue;
      const auto member = lead->section_key.instance_index;
      const auto body = branch.bodies.find(member);
      const VisualCurvePart* feeder = source.feeder(member);
      if (body == branch.bodies.end() || feeder == nullptr) continue;
      const auto& main = feeder->samples;
      const auto& outgoing = body->second->samples;
      // Leave the cable before the clamp, then curve toward its own branch member.
      const double limit = room - std::max(fit.before_m(), fit.after_m());
      const double offset =
          fit.route_start ? std::clamp(fit.route_start->local_position.x, -limit, limit) : 0.0;
      const double along_main = distance_on_path(main, spec.source_point) + sign * (offset + tap_length * taps_on[feeder]++);
      const auto takeoff = sample_at_distance(main, along_main);
      lead->boundary_a = lead->attachment_point = takeoff.point;
      lead->tangent_a = ScaleVec(takeoff.tangent, sign);
      lead->boundary_b = endpoint.is_start ? outgoing.front() : outgoing.back();
      lead->tangent_b = endpoint.is_start ? safe_unit(outgoing[1] - outgoing.front(), lead->tangent_b)
                                          : safe_unit(outgoing[outgoing.size() - 2] - outgoing.back(), lead->tangent_b);
      std::optional<placed_tap> joint;
      if (tap.outlet && std::min(along_main, PolylineLength(main) - along_main) > tap_length) {
        joint = place_tap(tap, takeoff.point, lead->tangent_a, lead->boundary_b - takeoff.point, feeder->wire_radius_m,
                          lead->wire_radius_m, key + ":" + std::to_string(member));
        lead->boundary_a = joint->outlet;
      }
      lead->samples.clear();
      lead->bezier_control_points.clear();
      if (fit.route_start && fit.route_end && fit.start_handle && fit.end_handle) {
        // Carry the two edited handle offsets on the actual wire endpoints.
        const auto vector_world = [&](const Vec3d& v) { return RotateEulerXYZDeg(v, model.world_transform.rotation_euler_deg); };
        const Vec3d outgoing_axis = vector_world({0, 0, 1});
        const Vec3d h1 = fit.start_handle->local_position - fit.route_start->local_position;
        const Vec3d h2 = fit.route_end->local_position - fit.end_handle->local_position;
        const Vec3d start_handle = vector_world(h1) + ScaleVec(lead->tangent_a - axis, h1.x);
        const Vec3d end_handle = vector_world(h2) + ScaleVec(lead->tangent_b - outgoing_axis, h2.z);
        append_cubic_section(lead->boundary_a, ScaleVec(start_handle, 3), lead->boundary_b, ScaleVec(end_handle, 3),
                             true, &lead->bezier_control_points, &lead->samples);
      } else {
        append_patch_section(lead->boundary_a, lead->tangent_a, lead->boundary_b, lead->tangent_b,
                             true, &lead->bezier_control_points, &lead->samples);
      }
      if (joint) {
        lead->samples.insert(lead->samples.begin(), joint->start);
        const Vec3d onward = lead->tangent_b;
        set_lead_path(*lead, std::move(lead->samples), onward);
        lead->attachment_point = lead->boundary_a;
        lead->fittings.push_back(std::move(joint->model));
      }
      lead->bounds = curve_part_bounds(lead->samples);
    }
    branch.support->fittings.push_back(std::move(model));
  }
  Takeoffs takeoffs;
  for (const auto& spec : specs) {
    if (!spec.endpoint.section_key.is_base()) continue;
    const auto path = paths.find(spec.endpoint.section_key.logical_span_id);
    if (path == paths.end()) continue;
    for (const auto* lead : path->second.leads) {
      if (lead->source_node_id == spec.endpoint.node_id && lead->has_attachment_point)
        takeoffs[spec.source_span_id].push_back(lead->attachment_point);
    }
  }
  return takeoffs;
}

std::vector<Vec3d> slice_path(const std::vector<Vec3d> &path, double a, double b) {
  std::vector<Vec3d> result{sample_at_distance(path, a).point};
  double s = 0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    s += Length(path[i] - path[i - 1]);
    if (s >= b - kLengthToleranceM)
      break;
    if (s > a + kLengthToleranceM)
      result.push_back(path[i]);
  }
  result.push_back(sample_at_distance(path, b).point);
  return result;
}

// The model carries the line through its own sockets, so the carrier is only
// cut back far enough for the join to meet them squarely.
constexpr double kInlineJoinM = 0.025;

// A displayed member may already be trimmed or offset. Compare on its bound
// source curve, in the same arc-length coordinates as the saved intervals.
bool overlaps_hidden_interval(const DetailCurve& source, const LineFitting& fit, const Vec3d& point) {
  if (source.hidden_intervals.empty()) return false;
  const auto cut = attachment_interval(source.Length(), distance_on_path(source.sample_points, point),
                                       fit.entry->local_position, fit.exit->local_position);
  return std::ranges::any_of(source.hidden_intervals, [&](const auto& used) {
    return attachment_intervals_overlap(used, cut);
  });
}

// Place one derived Attachment on its displayed carrier. The messenger stays
// continuous. All optical members enter the same enclosure below it.
void insert_inline_attachment(const LineFitting &fit, const std::vector<VisualCurvePart *> &members, const path_sample& axis,
                              const CableTemplate& cable, ModelAssemblyTemplateId template_id,
                              std::vector<VisualCurvePart> &extra) {
  auto &carrier = *members.front();
  auto pose =
      place_line_model(*fit.part, axis.point, axis.tangent, WorldUp(),
                       "inline:" + std::to_string(carrier.source_span_id) + ":" + std::to_string(template_id));
  const Vec3d entry = transform_mount_point(pose.world_transform, fit.entry->local_position);
  const Vec3d exit = transform_mount_point(pose.world_transform, fit.exit->local_position);
  const double ramp = kInlineJoinM;
  struct MemberCut {
    VisualCurvePart* member;
    double total;
    CurveLengthInterval cut;
    bool before = true;
    bool after = true;
  };
  std::vector<MemberCut> cuts;
  const auto carrier_cut = attachment_interval(PolylineLength(carrier.samples), distance_on_path(carrier.samples, axis.point),
                                               fit.entry->local_position, fit.exit->local_position);
  for (auto* member : members) {
    const auto& points = member->samples;
    const double total = PolylineLength(points);
    if (winds_round_cable(member->supplemental_kind)) {
      // The winding begins some way from the pole, perhaps behind the enclosure.
      const double first = distance_on_path(carrier.samples, points.front());
      const double last = distance_on_path(carrier.samples, points.back());
      if (first >= carrier_cut.end_m || last <= carrier_cut.start_m) continue;
      const bool before = first < carrier_cut.start_m - ramp;
      const bool after = last > carrier_cut.end_m + ramp;
      if (!before && !after) return;
      cuts.push_back({member, total, {before ? distance_on_path(points, entry) : 0.0, after ? distance_on_path(points, exit) : total},
                      before, after});
      continue;
    }
    const auto cut = attachment_interval(total, distance_on_path(points, axis.point),
                                         fit.entry->local_position, fit.exit->local_position);
    if (cut.start_m <= ramp || total - cut.end_m <= ramp) return;
    cuts.push_back({member, total, cut});
  }
  for (const auto& [member, total, cut, before, after] : cuts) {
    const auto& points = member->samples;
    const bool wrap = winds_round_cable(member->supplemental_kind);
    auto left = slice_path(points, 0, std::max(0.0, cut.start_m - ramp));
    auto right = slice_path(points, std::min(total, cut.end_m + ramp), total);
    if (!wrap) {
      const Vec3d entry_direction = sample_at_distance(points, cut.start_m - ramp).tangent;
      const Vec3d exit_direction = sample_at_distance(points, cut.end_m + ramp).tangent;
      const Vec3d bow{};
      auto approach = connection_bend(left.back(), entry_direction, entry, axis.tangent, cable, bow);
      left.insert(left.end(), approach.begin() + 1, approach.end());
      auto join = connection_bend(exit, axis.tangent, right.front(), exit_direction, cable, bow);
      join.insert(join.end(), right.begin() + 1, right.end());
      right = std::move(join);
    }
    if (!before || !after) {
      set_path(*member, std::move(before ? left : right));
      continue;
    }
    VisualCurvePart tail = *member;
    tail.piece_index = 1;
    tail.fittings.clear();
    set_path(tail, std::move(right));
    set_path(*member, std::move(left));
    extra.push_back(std::move(tail));
  }
  carrier.fittings.push_back(std::move(pose));
}

bool line_ends_at(const CoreState& state, const curve_endpoint_ref& endpoint) {
  return std::ranges::none_of(
      state.view().backbone_row_continuities_for_node(endpoint.node_id), [&](const SavedBackboneRowContinuity* held) {
        return held->a.edge_bundle_id == endpoint.edge_bundle_id || held->b.edge_bundle_id == endpoint.edge_bundle_id;
      });
}

// A line that goes no further is bound to the wire that carries it, so its cut
// ends sit in the grip instead of stopping in the air beside it.
void gather_into_grip(const Vec3d& grip, bool start, VisualCurvePart* member) {
  constexpr double kTaperM = 1.0;
  std::vector<Vec3d> points = member->samples;
  const Vec3d eye = start ? points.front() : points.back();
  for (Vec3d& point : points) {
    const double near = 1.0 - Length(point - eye) / kTaperM;
    if (near > 0.0) point = point + ScaleVec(grip - eye, near);
  }
  set_path(*member, std::move(points));
}

using GripSeats = std::unordered_map<ObjectId, std::vector<path_sample>>;

GripSeats add_span_equipment(const CoreState& state, const std::vector<curve_endpoint_ref>& endpoints,
                             const std::vector<DetailCurve>& source_curves, const Takeoffs& takeoffs,
                             VisualCurvePartCache& cache) {
  GripSeats seats;
  std::unordered_map<ObjectId, const VisualCurvePart*> suspended;
  std::map<ObjectId, std::vector<VisualCurvePart *>> carriers;
  for (auto &part : cache.parts) {
    if (part.kind == VisualCurvePartKind::kEdgeBody && part.has_section_key && part.section_key.rule_id == 0 &&
        part.section_key.rule_owner_id == 0)
      carriers[part.source_span_id].push_back(&part);
    if (part.supplemental_kind == VisualSupplementalKind::kSupportPath)
      suspended.emplace(part.source_span_id, &part);
    if (winds_round_cable(part.supplemental_kind))
      carriers[part.source_span_id].push_back(&part);
  }
  for (const auto& ep : endpoints) {
    const auto messenger = suspended.find(ep.section_key.logical_span_id);
    if (!ep.section_key.is_base() || messenger == suspended.end() || !carriers.contains(messenger->first) ||
        state.view().bundle_templates().at(ep.bundle_template_id).category == ConnectionCategory::kHighVoltage ||
        pole_for_saved_node(state, ep.node_id) == nullptr || !line_ends_at(state, ep)) continue;
    const std::vector<Vec3d>& carried = messenger->second->samples;
    for (VisualCurvePart* member : carriers.at(messenger->first)) {
      if (member->kind == VisualCurvePartKind::kEdgeBody) gather_into_grip(ep.is_start ? carried.front() : carried.back(), ep.is_start, member);
    }
  }
  std::vector<VisualCurvePart> extra;
  const auto first_high_voltage_row = [&](const curve_endpoint_ref &endpoint) {
    const auto view = state.view();
    const auto &rows = view.backbone_index().edge_bundles.at(endpoint.edge_id);
    for (const auto id : rows) {
      const auto *row = view.backbone_edge_bundle(id);
      const auto *bundle = row ? view.bundles().find(row->bundle_id) : nullptr;
      if (bundle &&
          view.bundle_templates().at(bundle->bundle_template_id).category == ConnectionCategory::kHighVoltage)
        return id == endpoint.edge_bundle_id;
    }
    return false;
  };
  for (const auto &ep : endpoints) {
    if (!ep.section_key.is_base())
      continue;
    const auto &tpl = state.view().bundle_templates().at(ep.bundle_template_id);
    const auto it = carriers.find(ep.section_key.logical_span_id);
    if (it == carriers.end())
      continue;
    auto &body = *it->second.front();
    const double length = PolylineLength(body.samples);
    if (length < kLengthToleranceM)
      continue;
    const auto *edge = state.view().backbone_edge(ep.edge_id);
    if (!edge)
      continue;
    const auto place_inline = [&](const std::vector<VisualCurvePart*>& members) {
      const auto& carrier = *members.front();
      if (carrier.samples.size() < 2) return;
      const auto choice = inline_choice(state, tpl, tpl.category == ConnectionCategory::kHighVoltage
                                                        ? ScaleVec(carrier.samples.front() + carrier.samples.back(), 0.5)
                                                        : source_curves.at(ep.source_curve_index).EvaluatePosition(0.5));
      if (!choice) return;
      const auto fit = fitting_for(state, tpl.inline_assembly_id, choice->pick);
      if (!fit.part) return;
      const auto along = inline_placement(
          tpl, PolylineLength(carrier.samples), choice->along, pole_for_saved_node(state, ep.node_id) != nullptr,
          pole_for_saved_node(state, edge->node_a == ep.node_id ? edge->node_b : edge->node_a) != nullptr);
      if (!along) return;
      const auto anchor = sample_at_distance(carrier.samples, *along);
      // The ground wire shares the span ID, but not the conductor's cuts.
      if (carrier.kind == VisualCurvePartKind::kEdgeBody &&
          overlaps_hidden_interval(source_curves.at(ep.source_curve_index), fit, anchor.point)) return;
      const auto nearby = takeoffs.find(carrier.source_span_id);
      const double clear = tpl.inline_clearance_m;
      if (clear > 0 && nearby != takeoffs.end()) {
        if (std::ranges::any_of(nearby->second, [&](const Vec3d& p) {
              return DistanceSquared(p, anchor.point) < clear * clear;
            })) return;
      }
      insert_inline_attachment(fit, members, anchor, state.view().cable_templates().at(tpl.cable_template_id),
                               tpl.inline_assembly_id, extra);
    };
    if (tpl.category != ConnectionCategory::kHighVoltage) {
      if (ep.is_start && suspended.contains(body.source_span_id))
        place_inline(it->second);
      continue;
    }
    if (ep.is_start && ep.lane_index == 0 && first_high_voltage_row(ep) &&
        edge_carries_ground_wire(state.view(), *edge)) {
      const auto tip = [&](ObjectId node) -> std::optional<Vec3d> {
        const auto *pole = pole_for_saved_node(state, node);
        return pole ? pole_model_socket(state, *pole, kGroundWireSocket) : std::nullopt;
      };
      const auto a = tip(edge->node_a), b = tip(edge->node_b);
      if (a && b) {
        VisualCurvePart ground = body;
        ground.kind = VisualCurvePartKind::kSupplemental;
        ground.supplemental_kind = VisualSupplementalKind::kGroundWire;
        apply_support_wire_appearance(state, &ground);
        ground.fittings.clear();
        std::vector<Vec3d> points;
        const double loose = 1.0 + 0.2 * DrawAt(state.view().variation_settings(), ScaleVec(*a + *b, 0.5), 0);
        const double sag = state.view().geometry_settings().sag_enabled ? std::min(0.65, length * 0.017) * loose : 0.0;
        for (int j = 0; j <= 24; ++j) {
          double t = j / 24.0;
          points.push_back(*a + ScaleVec(*b - *a, t) - ScaleVec(WorldUp(), 4 * t * (1 - t) * sag));
        }
        set_path(ground, std::move(points));
        place_inline({&ground});
        extra.push_back(std::move(ground));
      }
    }
    if (!ep.grip_distance_m) continue;
    const Pole* pole = pole_for_saved_node(state, ep.node_id);
    if (!pole) continue;
    const auto frame = BuildPoleFrame(pole->world_transform, 0);
    for (auto* member : it->second) {
      if (member->kind != VisualCurvePartKind::kEdgeBody) continue;
      const auto& points = member->samples;
      const double total = PolylineLength(points);
      const double inset = *ep.grip_distance_m;
      const Vec3d eye = ep.is_start ? points.front() : points.back();
      auto grip = *member;
      grip.kind = VisualCurvePartKind::kSupplemental;
      grip.supplemental_kind = VisualSupplementalKind::kGripWire;
      grip.source_node_id = ep.node_id;
      grip.fittings.clear();
      apply_support_wire_appearance(state, &grip);
      set_path(*member, ep.is_start ? slice_path(points, inset, total) : slice_path(points, 0, total - inset));
      const path_sample seat = ep.is_start ? path_sample{member->boundary_a, member->tangent_a}
                                           : path_sample{member->boundary_b, member->tangent_b};
      if (ep.jumper_peer_port_id != kInvalidObjectId) seats[ep.port_id].push_back(seat);
      const double clearance = state.view().pole_radius_at_height_m(*pole, eye.z - frame.origin.z) + grip.wire_radius_m;
      std::vector<Vec3d> support{eye};
      append_lead_section(seat.point, ScaleVec(eye + seat.point, 0.5), frame, clearance, &support);
      set_path(grip, std::move(support));
      extra.push_back(std::move(grip));
    }
  }
  cache.parts.insert(cache.parts.end(), std::make_move_iterator(extra.begin()),
                     std::make_move_iterator(extra.end()));
  return seats;
}

std::uint64_t span_source_version(const CoreState& state, ObjectId span_id) {
  const SpanRuntimeState* runtime = state.view().find_span_runtime_state(span_id);
  return runtime == nullptr ? 0 : runtime->data_version;
}

std::uint64_t quantized_source_value(double value) {
  return static_cast<std::uint64_t>(std::llround(value * 1'000'000'000.0));
}

std::uint64_t body_source_version(std::uint64_t span_version, double start_u, double end_u) {
  std::uint64_t version = hash_combine(0, span_version);
  version = hash_combine(version, quantized_source_value(start_u));
  version = hash_combine(version, quantized_source_value(end_u));
  return version == 0 ? 1 : version;
}

// This run's layouts, then every other span's kept layout. Visiting them in
// place keeps a draw off a copy of the whole world's entries.
template <typename Visit>
void for_each_visual_curve_layout(const CoreState& state, const layout& made, Visit visit) {
  std::unordered_set<ObjectId> replaced{};
  replaced.reserve(made.entries.size());
  for (const SpanLayoutEntry& entry : made.entries) {
    replaced.insert(entry.span_id);
    visit(entry);
  }
  state.view().cache_state().span_layout_cache.for_each_layout_record(
      [&](ObjectId, const SpanLayoutCacheRecord&, const SpanLayoutEntry& existing) {
        instrumentation::count_graph_scan_visit();
        if (!replaced.contains(existing.span_id)) visit(existing);
      });
}

std::unordered_set<ObjectId> span_set_from(const std::vector<ObjectId>& span_ids) {
  std::unordered_set<ObjectId> out{};
  out.reserve(span_ids.size());
  for (ObjectId span_id : span_ids) {
    if (span_id != kInvalidObjectId) {
      out.insert(span_id);
    }
  }
  return out;
}

std::unordered_set<ObjectId> saved_nodes_for_spans(const CoreState& state, const std::unordered_set<ObjectId>& span_ids) {
  std::unordered_set<ObjectId> nodes{};
  for (ObjectId span_id : span_ids) {
    const SavedBackboneSpanBinding* binding = span_binding_for(state, span_id);
    const SavedBackboneEdgeBundle* edge_bundle =
        binding == nullptr ? nullptr : state.view().backbone_edge_bundle(binding->edge_bundle_id);
    const SavedBackboneEdge* edge = edge_bundle == nullptr ? nullptr : state.view().backbone_edge(edge_bundle->edge_id);
    if (edge == nullptr) {
      continue;
    }
    nodes.insert(edge->node_a);
    nodes.insert(edge->node_b);
  }
  return nodes;
}

std::unordered_set<ObjectId> visual_context_spans(
    const CoreState& state,
    const std::unordered_set<ObjectId>& changed_spans) {
  std::unordered_set<ObjectId> spans = changed_spans;
  if (spans.empty()) {
    return spans;
  }
  const std::unordered_set<ObjectId> nodes = saved_nodes_for_spans(state, spans);
  if (nodes.empty()) {
    return spans;
  }
  const BackboneIndex& index = state.view().backbone_index();
  for (ObjectId node_id : nodes) {
    const auto edges = index.node_edges.find(node_id);
    if (edges == index.node_edges.end()) continue;
    for (ObjectId edge_id : edges->second) {
      const auto bundles = index.edge_bundles.find(edge_id);
      if (bundles == index.edge_bundles.end()) continue;
      for (ObjectId edge_bundle_id : bundles->second) {
        const auto held = index.edge_bundle_spans.find(edge_bundle_id);
        if (held == index.edge_bundle_spans.end()) continue;
        spans.insert(held->second.begin(), held->second.end());
      }
    }
  }
  return spans;
}

layout visual_curve_layouts_for(const CoreState& state, const layout& made,
                                const std::unordered_set<ObjectId>& span_ids) {
  layout filtered{};
  if (span_ids.empty()) {
    for_each_visual_curve_layout(state, made, [&](const SpanLayoutEntry& entry) {
      filtered.entries.push_back(entry);
    });
    return filtered;
  }
  // The wanted spans are known, so each kept layout is looked up rather than
  // found by reading every layout the world holds.
  std::unordered_set<ObjectId> taken{};
  taken.reserve(made.entries.size());
  for (const SpanLayoutEntry& entry : made.entries) {
    if (!span_ids.contains(entry.span_id)) continue;
    taken.insert(entry.span_id);
    filtered.entries.push_back(entry);
  }
  std::vector<ObjectId> kept{};
  kept.reserve(span_ids.size());
  for (ObjectId span_id : span_ids) {
    if (!taken.contains(span_id)) kept.push_back(span_id);
  }
  std::sort(kept.begin(), kept.end());
  for (ObjectId span_id : kept) {
    const SpanLayoutView view = state.view().cache_state().span_layout_cache.layout_view(span_id);
    if (view.entry != nullptr) filtered.entries.push_back(*view.entry);
  }
  return filtered;
}

int visual_part_kind_order(VisualCurvePartKind kind) {
  switch (kind) {
  case VisualCurvePartKind::kEdgeBody:
    return 0;
  case VisualCurvePartKind::kNodePatch:
    return 1;
  case VisualCurvePartKind::kLead:
    return 2;
  case VisualCurvePartKind::kJumper:
    return 3;
  case VisualCurvePartKind::kSupplemental:
    return 4;
  }
  return 5;
}

bool section_key_less(const CableSectionKey& a, const CableSectionKey& b) {
  if (a.logical_span_id != b.logical_span_id) {
    return a.logical_span_id < b.logical_span_id;
  }
  if (a.edge_bundle_id != b.edge_bundle_id) {
    return a.edge_bundle_id < b.edge_bundle_id;
  }
  if (a.rule_owner_id != b.rule_owner_id) {
    return a.rule_owner_id < b.rule_owner_id;
  }
  if (a.rule_id != b.rule_id) {
    return a.rule_id < b.rule_id;
  }
  return a.instance_index < b.instance_index;
}

bool visual_part_less(const VisualCurvePart& a, const VisualCurvePart& b) {
  const int kind_a = visual_part_kind_order(a.kind);
  const int kind_b = visual_part_kind_order(b.kind);
  if (kind_a != kind_b) {
    return kind_a < kind_b;
  }
  if (a.source_span_id != b.source_span_id) {
    return a.source_span_id < b.source_span_id;
  }
  if (a.source_node_id != b.source_node_id) {
    return a.source_node_id < b.source_node_id;
  }
  if (a.bundle_template_id != b.bundle_template_id) {
    return a.bundle_template_id < b.bundle_template_id;
  }
  if (a.lane_index != b.lane_index) {
    return a.lane_index < b.lane_index;
  }
  if (a.has_section_key != b.has_section_key) {
    return a.has_section_key;
  }
  if (a.has_section_key && !same_cable_section(a.section_key, b.section_key)) {
    return section_key_less(a.section_key, b.section_key);
  }
  if (!a.has_section_key && a.section_count > 1 &&
      a.section_key.instance_index != b.section_key.instance_index) {
    return a.section_key.instance_index < b.section_key.instance_index;
  }
  if (a.cable_run_id != b.cable_run_id) {
    return a.cable_run_id < b.cable_run_id;
  }
  if (a.supplemental_kind != b.supplemental_kind) return a.supplemental_kind < b.supplemental_kind;
  return a.piece_index < b.piece_index;
}

void sort_visual_parts(VisualCurvePartCache* cache) {
  if (cache == nullptr) {
    return;
  }
  std::sort(cache->parts.begin(), cache->parts.end(), visual_part_less);
  cache->indexed = false;
  cache->ordered = true;
}

void each_part_key(const VisualCurvePart& part, auto&& on_span, auto&& on_node) {
  if (part.source_span_id != kInvalidObjectId) on_span(part.source_span_id);
  if (part.has_section_key && part.section_key.logical_span_id != kInvalidObjectId &&
      part.section_key.logical_span_id != part.source_span_id) {
    on_span(part.section_key.logical_span_id);
  }
  if (part.source_node_id != kInvalidObjectId) on_node(part.source_node_id);
}

// A writable reference would copy the page the part sits on.
const VisualCurvePart& read_part(const VisualCurvePartCache& cache, std::size_t slot) { return cache.parts[slot]; }

void register_part_slot(VisualCurvePartCache* cache, std::size_t slot) {
  each_part_key(
      read_part(*cache, slot),
      [&](ObjectId span_id) { cache->parts_by_span[span_id].push_back(slot); },
      [&](ObjectId node_id) { cache->parts_by_node[node_id].push_back(slot); });
}

void forget_part_slot(VisualCurvePartCache* cache, std::size_t slot) {
  const auto drop = [&](auto& by, ObjectId key) {
    const auto held = by.find(key);
    if (held == by.end()) return;
    std::erase(held->second, slot);
    if (held->second.empty()) by.erase(held);
  };
  each_part_key(
      read_part(*cache, slot), [&](ObjectId span_id) { drop(cache->parts_by_span, span_id); },
      [&](ObjectId node_id) { drop(cache->parts_by_node, node_id); });
}

void renumber_part_slot(VisualCurvePartCache* cache, std::size_t from, std::size_t to) {
  const auto move = [&](auto& by, ObjectId key) {
    const auto held = by.find(key);
    if (held == by.end()) return;
    for (std::size_t& slot : held->second) {
      if (slot == from) slot = to;
    }
  };
  each_part_key(
      read_part(*cache, to), [&](ObjectId span_id) { move(cache->parts_by_span, span_id); },
      [&](ObjectId node_id) { move(cache->parts_by_node, node_id); });
}

void index_visual_parts(VisualCurvePartCache* cache) {
  if (cache->indexed) return;
  cache->parts_by_span.clear();
  cache->parts_by_node.clear();
  for (std::size_t slot = 0; slot < cache->parts.size(); ++slot) register_part_slot(cache, slot);
  cache->indexed = true;
}

std::vector<std::size_t> part_slots_for(VisualCurvePartCache* cache,
                                        const std::unordered_set<ObjectId>& changed_spans,
                                        const std::unordered_set<ObjectId>& affected_nodes) {
  index_visual_parts(cache);
  std::vector<std::size_t> slots{};
  const auto take = [&](const auto& by, ObjectId key) {
    const auto held = by.find(key);
    if (held == by.end()) return;
    slots.insert(slots.end(), held->second.begin(), held->second.end());
  };
  for (ObjectId span_id : changed_spans) take(cache->parts_by_span, span_id);
  for (ObjectId node_id : affected_nodes) take(cache->parts_by_node, node_id);
  std::sort(slots.begin(), slots.end());
  slots.erase(std::unique(slots.begin(), slots.end()), slots.end());
  return slots;
}

// Highest slot first, so what moves into a freed slot is always a part that stays.
void drop_part_slots(VisualCurvePartCache* cache, const std::vector<std::size_t>& slots,
                     auto&& on_removed) {
  for (auto it = slots.rbegin(); it != slots.rend(); ++it) {
    const std::size_t slot = *it;
    forget_part_slot(cache, slot);
    on_removed(std::move(cache->parts[slot]));
    const std::size_t last = cache->parts.size() - 1;
    if (slot != last) {
      cache->parts[slot] = std::move(cache->parts[last]);
      renumber_part_slot(cache, last, slot);
      // What moved up came from the end, so the list no longer reads in order.
      cache->ordered = false;
    }
    cache->parts.pop_back();
  }
}

void append_visual_part(VisualCurvePartCache* cache, VisualCurvePart part) {
  cache->parts.push_back(std::move(part));
  if (cache->indexed) register_part_slot(cache, cache->parts.size() - 1);
}

bool visual_part_touches(const VisualCurvePart& part,
                         const std::unordered_set<ObjectId>& changed_spans,
                         const std::unordered_set<ObjectId>& affected_nodes) {
  if (part.source_span_id != kInvalidObjectId && changed_spans.contains(part.source_span_id)) {
    return true;
  }
  if (part.has_section_key && changed_spans.contains(part.section_key.logical_span_id)) {
    return true;
  }
  return part.source_node_id != kInvalidObjectId && affected_nodes.contains(part.source_node_id);
}

bool visual_diagnostic_touches(const VisualCurveDiagnostic& diagnostic,
                               const std::unordered_set<ObjectId>& changed_spans,
                               const std::unordered_set<ObjectId>& affected_nodes) {
  return (diagnostic.source_span_id != kInvalidObjectId &&
          changed_spans.contains(diagnostic.source_span_id)) ||
         (diagnostic.source_node_id != kInvalidObjectId &&
          affected_nodes.contains(diagnostic.source_node_id));
}


VisualCurvePartCache merge_visual_changes(const CoreState& state, VisualCurvePartCache rebuilt,
                                          const std::unordered_set<ObjectId>& changed_spans,
                                          const std::unordered_set<ObjectId>& affected_nodes) {
  if (changed_spans.empty()) {
    sort_visual_parts(&rebuilt);
    return rebuilt;
  }
  VisualCurvePartCache merged = state.view().visual_curve_parts();
  replace_affected_visual_parts(
      &merged, changed_spans, affected_nodes,
      affected_visual_parts(std::move(rebuilt), changed_spans, affected_nodes));
  return merged;
}

// Which lines hang from which, by where `layout_of` has them.
template<class LayoutOf>
struct tapped_lines {
  const CoreState& state;
  LayoutOf layout_of;

  // What a span taps is written on the span itself.
  std::vector<ObjectId> carriers_of(ObjectId span_id) const {
    std::vector<ObjectId> out{};
    const SpanLayoutEntry* entry = layout_of(span_id);
    if (entry == nullptr) return out;
    for (const auto* side : {&entry->start, &entry->end}) {
      if (!side->source_projection.valid()) continue;
      if (const auto* source = source_span_binding_for(state, side->source_projection))
        out.push_back(source->span_id);
    }
    return out;
  }
  std::vector<ObjectId> branches_of(ObjectId carrier_span_id) const {
    std::vector<ObjectId> out = spans_leaving_edge_of(state, carrier_span_id);
    std::erase_if(out, [&](ObjectId span_id) {
      const std::vector<ObjectId> carriers = carriers_of(span_id);
      return std::ranges::find(carriers, carrier_span_id) == carriers.end();
    });
    return out;
  }
  // A branch puts its clamp on the carrier and pulls it, which takes along
  // whatever else hangs off that carrier.
  std::unordered_set<ObjectId> moved_with(const std::vector<ObjectId>& spans) const {
    auto moved = span_set_from(spans);
    for (const auto branch : spans) {
      for (ObjectId carrier : carriers_of(branch)) moved.insert(carrier);
    }
    std::vector<ObjectId> pulled(moved.begin(), moved.end());
    for (std::size_t i = 0; i < pulled.size(); ++i) {
      for (ObjectId branch : branches_of(pulled[i])) {
        if (moved.insert(branch).second) pulled.push_back(branch);
      }
    }
    return moved;
  }
  // Where a line stands depends on everything that hangs from it, and on what it hangs from.
  void add_hanging_together(std::unordered_set<ObjectId>& spans) const {
    std::vector<ObjectId> work(spans.begin(), spans.end());
    for (std::size_t i = 0; i < work.size(); ++i) {
      const ObjectId span = work[i];
      for (const auto& next : {carriers_of(span), branches_of(span)}) {
        for (const ObjectId id : next) {
          if (spans.insert(id).second) work.push_back(id);
        }
      }
    }
  }
};

} // namespace

std::unordered_set<ObjectId> nodes_read_for(const CoreState& state, const std::vector<ObjectId>& spans) {
  const tapped_lines lines{state, [&](ObjectId span_id) {
    return state.view().cache_state().span_layout_cache.layout_view(span_id).entry;
  }};
  auto read = visual_context_spans(state, lines.moved_with(spans));
  lines.add_hanging_together(read);
  return saved_nodes_for_spans(state, read);
}

EditResult<VisualCurvePartCache> make_visual_curve_parts(const CoreState& state, const layout& made,
                                                         const std::vector<ObjectId>& scope_span_ids,
                                                         const curve* built_curves,
                                                         VisualCurvePartScope* scope) {
  EditResult<VisualCurvePartCache> result{};
  std::unordered_map<ObjectId, const SpanLayoutEntry*> entry_by_span{};
  entry_by_span.reserve(made.entries.size());
  for (const SpanLayoutEntry& entry : made.entries) entry_by_span.emplace(entry.span_id, &entry);
  const tapped_lines lines{state, [&](ObjectId span_id) -> const SpanLayoutEntry* {
    const auto held = entry_by_span.find(span_id);
    if (held != entry_by_span.end()) return held->second;
    return state.view().cache_state().span_layout_cache.layout_view(span_id).entry;
  }};
  auto changed_spans = lines.moved_with(scope_span_ids);
  const auto affected_nodes = saved_nodes_for_spans(state, changed_spans);
  std::unordered_set<ObjectId> met_spans{};
  // What a new line runs on from is now cut short of the pole it was drawn right up to.
  for (const ObjectId span_id : scope_span_ids) {
    const SavedBackboneSpanBinding* own = span_binding_for(state, span_id);
    if (own == nullptr || state.find_curve_cache(span_id) != nullptr) continue;
    for (const ObjectId node_id : saved_nodes_for_spans(state, {span_id})) {
      for (const SavedBackboneRowContinuity* held : state.view().backbone_row_continuities_for_node(node_id)) {
        const auto& other = held->a.edge_bundle_id == own->edge_bundle_id && held->a.lane_index == own->lane_index
                                ? held->b : held->a;
        const auto& mine = &other == &held->a ? held->b : held->a;
        if (mine.edge_bundle_id != own->edge_bundle_id || mine.lane_index != own->lane_index) continue;
        const auto spans = state.view().backbone_index().edge_bundle_spans.find(other.edge_bundle_id);
        if (spans == state.view().backbone_index().edge_bundle_spans.end()) continue;
        for (const ObjectId joined : spans->second) {
          const SavedBackboneSpanBinding* binding = span_binding_for(state, joined);
          if (binding != nullptr && binding->lane_index == other.lane_index && changed_spans.insert(joined).second)
            met_spans.insert(joined);
        }
      }
    }
  }
  auto context_spans = visual_context_spans(state, changed_spans);
  lines.add_hanging_together(context_spans);
  // Each of those is cut short where it runs on, at its far end as well.
  const auto read_nodes = saved_nodes_for_spans(state, context_spans);
  context_spans = visual_context_spans(state, context_spans);
  const layout placed = visual_curve_layouts_for(state, made, context_spans);
  std::unordered_map<ObjectId, const DetailCurve*> built_curve_by_span{};
  if (built_curves != nullptr) {
    built_curve_by_span.reserve(built_curves->data.size());
    for (const auto& [span_id, detail] : built_curves->data) {
      built_curve_by_span.emplace(span_id, &detail);
    }
  }
  VisualCurvePartCache out{};
  auto fail = [&](std::string message) {
    result.error = std::move(message);
  };
  std::vector<visual_cable_section> sections{};
  sections.reserve(placed.entries.size());
  for (const SpanLayoutEntry& entry : placed.entries) {
    const SavedBackboneSpanBinding* binding = span_binding_for(state, entry.span_id);
    if (binding == nullptr) {
      out.diagnostics.push_back(
          {kInvalidObjectId, entry.span_id, kInvalidBundleTemplateId, 0, "span binding missing"});
      continue;
    }
    const Span* span = state.view().spans().find(entry.span_id);
    const Bundle* bundle = span == nullptr ? nullptr : state.view().bundles().find(span->bundle_id);
    if (span == nullptr || bundle == nullptr) {
      out.diagnostics.push_back(
          {kInvalidObjectId, entry.span_id, kInvalidBundleTemplateId, binding->lane_index, "span bundle missing"});
      continue;
    }
    const SavedBackbonePortBinding* start_binding =
        port_binding_for(state, binding->edge_bundle_id, binding->lane_index, entry.start.port_id);
    const SavedBackbonePortBinding* end_binding =
        port_binding_for(state, binding->edge_bundle_id, binding->lane_index, entry.end.port_id);
    if (start_binding == nullptr || end_binding == nullptr) {
      out.diagnostics.push_back(
          {kInvalidObjectId, entry.span_id, bundle->bundle_template_id, binding->lane_index,
           "endpoint port binding missing or ambiguous"});
      continue;
    }
    visual_cable_section section{};
    section.layout.key.logical_span_id = entry.span_id;
    section.layout.key.edge_bundle_id = binding->edge_bundle_id;
    section.layout.endpoint_a = entry.start.endpoint_world;
    section.layout.endpoint_b = entry.end.endpoint_world;
    section.layout.endpoint_a_pole_type_id = pole_type_for_port(state, entry.start.port_id);
    section.layout.endpoint_b_pole_type_id = pole_type_for_port(state, entry.end.port_id);
    section.layout.endpoint_a_band_id = start_binding->placement_band_id;
    section.layout.endpoint_b_band_id = end_binding->placement_band_id;
    section.start_node_id = entry.start.endpoint_node_id;
    section.end_node_id = entry.end.endpoint_node_id;
    section.start_port_id = entry.start.port_id;
    section.end_port_id = entry.end.port_id;
    const EditResult<ObjectId> start_peer =
        derived_jumper_peer_port(state, *start_binding);
    const EditResult<ObjectId> end_peer =
        derived_jumper_peer_port(state, *end_binding);
    if (!start_peer.ok || !end_peer.ok) {
      fail(start_peer.ok ? end_peer.error : start_peer.error);
      return result;
    }
    section.start_jumper_peer_port_id = start_peer.value;
    section.end_jumper_peer_port_id = end_peer.value;
    section.start_row_key = start_binding->row_key;
    section.end_row_key = end_binding->row_key;
    section.start_source_projection = entry.start.source_projection;
    section.end_source_projection = entry.end.source_projection;
    sections.push_back(section);
  }
  out.stats.sections = sections.size();

  std::vector<curve_endpoint_ref> endpoints{};
  std::vector<DetailCurve> source_curves{};
  endpoints.reserve(sections.size() * 2);
  source_curves.reserve(sections.size());
  const Vec3d fallback_dir{1.0, 0.0, 0.0};

  for (visual_cable_section& section : sections) {
    const CableSectionLayout& entry = section.layout;
    const Span* span = state.view().spans().find(entry.key.logical_span_id);
    const SavedBackboneSpanBinding* binding = span_binding_for(state, entry.key.logical_span_id);
    const SavedBackboneEdgeBundle* edge_bundle =
        binding == nullptr ? nullptr : state.view().backbone_edge_bundle(binding->edge_bundle_id);
    if (span == nullptr || binding == nullptr || edge_bundle == nullptr) {
      out.diagnostics.push_back(
          {kInvalidObjectId, entry.key.logical_span_id, kInvalidBundleTemplateId, 0,
           "curve source identity missing"});
      continue;
    }
    const Bundle* bundle = state.view().bundles().find(span->bundle_id);
    if (bundle == nullptr) {
      out.diagnostics.push_back(
          {kInvalidObjectId, entry.key.logical_span_id, kInvalidBundleTemplateId, binding->lane_index,
           "curve source bundle missing"});
      continue;
    }
    const BundleTemplateId template_id = bundle->bundle_template_id;
    const Vec3d chord = entry.endpoint_b - entry.endpoint_a;
    const double span_length = Length(chord);
    DetailCurve source_curve{};
    bool has_curve_tangent = false;
    if (entry.key.is_base()) {
      const auto built = built_curve_by_span.find(entry.key.logical_span_id);
      if (built != built_curve_by_span.end() && built->second->sample_points.size() >= 2) {
        source_curve = *built->second;
        has_curve_tangent = true;
      } else if (const CurveCacheEntry* cached = state.find_curve_cache(entry.key.logical_span_id);
                 cached != nullptr && cached->detail.sample_points.size() >= 2) {
        source_curve = cached->detail;
        has_curve_tangent = true;
      }
    }
    if (!has_curve_tangent) {
      const EditResult<DetailCurve> built =
          make_curve_between(state, entry.key.logical_span_id, entry.endpoint_a, entry.endpoint_b);
      if (built.ok && built.value.sample_points.size() >= 2) {
        source_curve = built.value;
        has_curve_tangent = true;
      }
    }
    const std::size_t source_curve_index = source_curves.size();
    if (has_curve_tangent) {
      source_curves.push_back(std::move(source_curve));
      section.source_curve_index = source_curve_index;
    }
    const Vec3d start_away = has_curve_tangent
        ? source_curves[source_curve_index].EvaluateTangent(0.0)
        : safe_unit(chord, fallback_dir);
    const Vec3d end_away = has_curve_tangent
        ? ScaleVec(source_curves[source_curve_index].EvaluateTangent(1.0), -1.0)
        : safe_unit(ScaleVec(chord, -1.0), ScaleVec(fallback_dir, -1.0));

    curve_endpoint_ref start{};
    start.section_key = entry.key;
    start.node_id = section.start_row_key.node_id != kInvalidObjectId
        ? section.start_row_key.node_id
        : saved_node_id_for_endpoint(state, section.start_node_id);
    start.edge_id = edge_bundle->edge_id;
    start.edge_bundle_id = edge_bundle->edge_bundle_id;
    start.bundle_id = span->bundle_id;
    start.port_id = section.start_port_id;
    start.jumper_peer_port_id = section.start_jumper_peer_port_id;
    start.bundle_template_id = template_id;
    start.lane_index = binding->lane_index;
    start.pole_type_id = entry.endpoint_a_pole_type_id;
    start.band_id = entry.endpoint_a_band_id;
    start.row_key = section.start_row_key;
    start.point = entry.endpoint_a;
    start.away_from_node = start_away;
    start.source_projection = section.start_source_projection;
    start.span_length_m = span_length;
    start.source_curve_index = source_curve_index;
    start.has_curve_tangent = has_curve_tangent;
    start.is_start = true;
    endpoints.push_back(start);

    curve_endpoint_ref end = start;
    end.node_id = section.end_row_key.node_id != kInvalidObjectId
        ? section.end_row_key.node_id
        : saved_node_id_for_endpoint(state, section.end_node_id);
    end.port_id = section.end_port_id;
    end.jumper_peer_port_id = section.end_jumper_peer_port_id;
    end.pole_type_id = entry.endpoint_b_pole_type_id;
    end.band_id = entry.endpoint_b_band_id;
    end.row_key = section.end_row_key;
    end.point = entry.endpoint_b;
    end.away_from_node = end_away;
    end.source_projection = section.end_source_projection;
    end.is_start = false;
    endpoints.push_back(end);
  }

  std::vector<curve_boundary> boundaries{};
  boundary_index_map boundary_index{};
  std::vector<curve_patch_spec> patch_specs{};
  std::vector<source_lead_spec> source_lead_specs{};

  std::vector<curve_patch_key> patch_key_order{};
  std::unordered_set<curve_patch_key, curve_patch_key_hash, curve_patch_key_equal> seen_patch_keys{};
  patch_key_order.reserve(endpoints.size());
  for (std::size_t endpoint_index = 0; endpoint_index < endpoints.size(); ++endpoint_index) {
    const curve_patch_key key = patch_key_for(endpoints[endpoint_index]);
    if (seen_patch_keys.insert(key).second) {
      patch_key_order.push_back(key);
    }
  }

  std::unordered_map<continuity_endpoint_key, std::vector<std::size_t>,
                     continuity_endpoint_key_hash, continuity_endpoint_key_equal>
      endpoints_by_continuity_key{};
  endpoints_by_continuity_key.reserve(endpoints.size());
  for (std::size_t endpoint_index = 0; endpoint_index < endpoints.size(); ++endpoint_index) {
    const curve_endpoint_ref& endpoint = endpoints[endpoint_index];
    endpoints_by_continuity_key[continuity_endpoint_key{
        endpoint.node_id, endpoint.edge_bundle_id, endpoint.lane_index}].push_back(endpoint_index);
  }
  auto has_any_endpoint = [&](ObjectId edge_bundle_id, std::size_t lane) {
    return std::any_of(endpoints_by_continuity_key.begin(), endpoints_by_continuity_key.end(), [&](const auto& item) {
      return item.first.edge_bundle_id == edge_bundle_id && item.first.lane_index == lane;
    });
  };
  std::unordered_map<curve_patch_key, std::vector<std::pair<std::size_t, std::size_t>>,
                     curve_patch_key_hash, curve_patch_key_equal>
      continuity_pairs_by_patch_key{};
  continuity_pairs_by_patch_key.reserve(endpoints.size());
  std::vector<const SavedBackboneRowContinuity*> drawn_continuities{};
  if (changed_spans.empty()) {
    for (const SavedBackboneRowContinuity& held : state.view().backbone().row_continuities) {
      drawn_continuities.push_back(&held);
    }
  } else {
    for (ObjectId node_id : read_nodes) {
      const auto held = state.view().backbone_row_continuities_for_node(node_id);
      drawn_continuities.insert(drawn_continuities.end(), held.begin(), held.end());
    }
    // They all point into one array, so this is the order a reading of it gives.
    std::sort(drawn_continuities.begin(), drawn_continuities.end(),
              std::less<const SavedBackboneRowContinuity*>{});
  }
  for (const SavedBackboneRowContinuity* continuity_held : drawn_continuities) {
    const SavedBackboneRowContinuity& continuity = *continuity_held;
    const auto a_it = endpoints_by_continuity_key.find(
        continuity_endpoint_key{continuity.node_id, continuity.a.edge_bundle_id, continuity.a.lane_index});
    const auto b_it = endpoints_by_continuity_key.find(
        continuity_endpoint_key{continuity.node_id, continuity.b.edge_bundle_id, continuity.b.lane_index});
    if (a_it == endpoints_by_continuity_key.end() || b_it == endpoints_by_continuity_key.end()) {
      if (!has_any_endpoint(continuity.a.edge_bundle_id,
                            continuity.a.lane_index) ||
          !has_any_endpoint(continuity.b.edge_bundle_id,
                            continuity.b.lane_index)) {
        out.diagnostics.push_back(
            {continuity.node_id, kInvalidObjectId, kInvalidBundleTemplateId, 0,
             "continuity endpoint absent from derived sections: a=" +
                 std::to_string(continuity.a.edge_bundle_id) + "/" +
                 std::to_string(continuity.a.lane_index) + " b=" +
                 std::to_string(continuity.b.edge_bundle_id) + "/" +
                 std::to_string(continuity.b.lane_index)});
        continue;
      }
      const SavedBackboneEdgeBundle* a_bundle = state.view().backbone_edge_bundle(continuity.a.edge_bundle_id);
      const SavedBackboneEdgeBundle* b_bundle = state.view().backbone_edge_bundle(continuity.b.edge_bundle_id);
      std::string endpoint_nodes{};
      for (const auto& item : endpoints_by_continuity_key) {
        if ((item.first.edge_bundle_id == continuity.a.edge_bundle_id &&
             item.first.lane_index == continuity.a.lane_index) ||
            (item.first.edge_bundle_id == continuity.b.edge_bundle_id &&
             item.first.lane_index == continuity.b.lane_index)) {
          endpoint_nodes += " key=" + std::to_string(item.first.node_id) + "/" +
                            std::to_string(item.first.edge_bundle_id) + "/" +
                            std::to_string(item.first.lane_index);
        }
      }
      fail("backbone internal: row continuity endpoint is missing node=" +
           std::to_string(continuity.node_id) + " a=" + std::to_string(continuity.a.edge_bundle_id) +
           "/" + std::to_string(continuity.a.lane_index) + " b=" +
           std::to_string(continuity.b.edge_bundle_id) + "/" + std::to_string(continuity.b.lane_index) +
           endpoint_nodes);
      return result;
    }
    for (std::size_t endpoint_a_index : a_it->second) {
      for (std::size_t endpoint_b_index : b_it->second) {
        const curve_endpoint_ref& endpoint_a = endpoints[endpoint_a_index];
        const curve_endpoint_ref& endpoint_b = endpoints[endpoint_b_index];
        if (endpoint_a.edge_id == endpoint_b.edge_id) {
          continue;
        }
        if (endpoint_a.section_key.is_base() && endpoint_b.section_key.is_base()) {
          endpoints[endpoint_a_index].continuation_span_id = endpoint_b.section_key.logical_span_id;
          endpoints[endpoint_b_index].continuation_span_id = endpoint_a.section_key.logical_span_id;
        }
        const curve_patch_key key = patch_key_for(endpoint_a);
        if (!same_key(key, patch_key_for(endpoint_b))) {
          const curve_patch_key peer_key = patch_key_for(endpoint_b);
          out.diagnostics.push_back(
              {continuity.node_id, endpoint_a.section_key.logical_span_id,
               endpoint_a.bundle_template_id, endpoint_a.lane_index,
               "continuity patch key mismatch: pole=" +
                   std::to_string(key.pole_type_id) + "/" +
                   std::to_string(peer_key.pole_type_id) + " band=" +
                   std::to_string(key.band_id) + "/" +
                   std::to_string(peer_key.band_id) + " rule_owner=" +
                   std::to_string(key.rule_owner_id) + "/" +
                   std::to_string(peer_key.rule_owner_id) + " rule=" +
                   std::to_string(key.rule_id) + "/" +
                   std::to_string(peer_key.rule_id) + " instance=" +
                   std::to_string(key.instance_index) + "/" +
                   std::to_string(peer_key.instance_index)});
          continue;
        }
        continuity_pairs_by_patch_key[key].push_back({endpoint_a_index, endpoint_b_index});
      }
    }
  }

  for (const curve_patch_key& key : patch_key_order) {
    const auto candidates_it = continuity_pairs_by_patch_key.find(key);
    if (candidates_it == continuity_pairs_by_patch_key.end() || candidates_it->second.empty()) {
      continue;
    }
    const std::vector<std::pair<std::size_t, std::size_t>>& candidates = candidates_it->second;
    std::unordered_set<std::size_t> used_group_endpoints{};
    bool ambiguous = false;
    for (const auto& candidate : candidates) {
      if (!used_group_endpoints.insert(candidate.first).second ||
          !used_group_endpoints.insert(candidate.second).second) {
        ambiguous = true;
        break;
      }
    }
    if (ambiguous) {
      fail("backbone internal: multiple overlapping connectivity-owned patch pairs");
      return result;
    }

    for (const auto& candidate : candidates) {
      const curve_endpoint_ref& raw_patch_a = endpoints[candidate.first];
      const curve_endpoint_ref& raw_patch_b = endpoints[candidate.second];
      // Out in a span each line is clamped to the one it meets, so nothing runs
      // on from one to the other.
      if (raw_patch_a.source_projection.valid() && raw_patch_b.source_projection.valid()) continue;
      const curve_endpoint_ref& patch_a =
          section_key_less(raw_patch_a.section_key, raw_patch_b.section_key) ? raw_patch_a : raw_patch_b;
      const curve_endpoint_ref& patch_b =
          section_key_less(raw_patch_a.section_key, raw_patch_b.section_key) ? raw_patch_b : raw_patch_a;
      if (!patch_a.has_curve_tangent || !patch_b.has_curve_tangent) {
        fail("backbone internal: patch endpoint tangent missing");
        return result;
      }
      if (patch_a.jumper_peer_port_id != kInvalidObjectId ||
          patch_b.jumper_peer_port_id != kInvalidObjectId) {
        out.diagnostics.push_back(
            {key.node_id, patch_a.section_key.logical_span_id,
             key.bundle_template_id, key.lane_index,
             "continuity node patch suppressed by sharp jumper peer"});
        continue;
      }
      const std::uint64_t cable = cable_key(state, patch_a.bundle_id, key.lane_index);
      const double turn_rad = std::acos(std::clamp(-Dot(patch_a.away_from_node, patch_b.away_from_node), -1.0, 1.0));
      const double a_len = crossing_reach(state, patch_a, source_curves[patch_a.source_curve_index], cable, turn_rad);
      const double b_len = crossing_reach(state, patch_b, source_curves[patch_b.source_curve_index], cable, turn_rad);
      if (a_len <= kLengthToleranceM || b_len <= kLengthToleranceM) {
        fail("backbone internal: patch boundary length is zero");
        return result;
      }

      curve_boundary a_boundary = boundary_from_source_curve(
          patch_a, source_curves[patch_a.source_curve_index], a_len);
      insert_boundary_once(&boundaries, &boundary_index, a_boundary);

      curve_boundary b_boundary = boundary_from_source_curve(
          patch_b, source_curves[patch_b.source_curve_index], b_len);
      insert_boundary_once(&boundaries, &boundary_index, b_boundary);
      patch_specs.push_back({key, patch_a, patch_b, ScaleVec(patch_a.point + patch_b.point, 0.5)});
    }
  }

  for (const curve_endpoint_ref& endpoint : endpoints) {
    if (!endpoint.source_projection.valid() || !endpoint.has_curve_tangent ||
        endpoint.source_curve_index >= source_curves.size()) {
      continue;
    }
    const SavedBackboneSpanBinding* source_binding =
        source_span_binding_for(state, endpoint.source_projection);
    const SavedBackboneEdge* source_edge =
        state.view().backbone_edge(endpoint.source_projection.source_edge_id);
    const std::optional<Vec3d> source_point =
        source_edge_projection_world(state, endpoint.source_projection);
    if (source_binding == nullptr || source_edge == nullptr || !source_point.has_value()) {
      out.diagnostics.push_back(
          {endpoint.node_id, endpoint.section_key.logical_span_id,
           endpoint.bundle_template_id, endpoint.lane_index,
           "midspan source lead projection is missing"});
      continue;
    }

    DetailCurve source_curve{};
    if (const CurveCacheEntry* cached = state.find_curve_cache(source_binding->span_id);
        cached != nullptr && cached->detail.sample_points.size() >= 2) {
      source_curve = cached->detail;
    } else {
      const SpanLayoutView source_layout = state.span_layout(source_binding->span_id);
      if (!source_layout.has_layout()) {
        out.diagnostics.push_back(
            {endpoint.node_id, endpoint.section_key.logical_span_id,
             endpoint.bundle_template_id, endpoint.lane_index,
             "midspan source lead layout is missing"});
        continue;
      }
      const EditResult<DetailCurve> built =
          make_curve(state, source_binding->span_id, *source_layout.entry);
      if (!built.ok || built.value.sample_points.size() < 2) {
        out.diagnostics.push_back(
            {endpoint.node_id, endpoint.section_key.logical_span_id,
             endpoint.bundle_template_id, endpoint.lane_index,
             "midspan source lead curve is missing"});
        continue;
      }
      source_curve = built.value;
    }

    const double t = std::clamp(endpoint.source_projection.t, 0.0, 1.0);
    const bool source_forward =
        endpoint.source_projection.from_node_id == source_edge->node_a;
    const double u = source_forward ? t : 1.0 - t;
    Vec3d source_tangent = source_curve.EvaluateTangent(u);
    if (!source_forward) {
      source_tangent = ScaleVec(source_tangent, -1.0);
    }
    if (!Normalize(&source_tangent)) {
      source_tangent = endpoint.away_from_node;
    }
    // A taut branch leaves its line by the wider angle. Read off the supports,
    // so every line of the branch turns the same way.
    if (Dot(run_between(state, *source_edge, endpoint.source_projection.from_node_id),
            run_between(state, *state.view().backbone_edge(endpoint.edge_id), endpoint.node_id)) < 0.0) {
      source_tangent = ScaleVec(source_tangent, -1.0);
    }

    const auto& bundle_template = state.view().bundle_templates().at(endpoint.bundle_template_id);
    const auto fitting = fitting_for(state, bundle_template.support_branch_assembly_id);
    const double join = bundle_template.span_visual_assembly.support_path_enabled && fitting.route_end
                            ? fitting.route_end->local_position.z : kNodePatchHorizontalLengthM;
    const double lead_len = std::min(join, endpoint.span_length_m * kNodePatchMaxSpanFraction);
    if (lead_len <= kLengthToleranceM) {
      continue;
    }
    curve_boundary branch_boundary = boundary_from_source_curve(
        endpoint, source_curves[endpoint.source_curve_index], lead_len);
    insert_boundary_once(&boundaries, &boundary_index, branch_boundary);
    source_lead_specs.push_back(
        {endpoint, branch_boundary, source_binding->span_id, *source_point, source_tangent});
  }

  const cable_run_assignments cable_runs = derive_cable_run_ids(sections, patch_specs);

  for (const visual_cable_section& section : sections) {
    const CableSectionLayout& entry = section.layout;
    const Span* span = state.view().spans().find(entry.key.logical_span_id);
    const SavedBackboneSpanBinding* binding = span_binding_for(state, entry.key.logical_span_id);
    const SavedBackboneEdgeBundle* edge_bundle =
        binding == nullptr ? nullptr : state.view().backbone_edge_bundle(binding->edge_bundle_id);
    if (span == nullptr || binding == nullptr || edge_bundle == nullptr) {
      continue;
    }
    const Bundle* bundle = state.view().bundles().find(span->bundle_id);
    if (bundle == nullptr) {
      continue;
    }
    const BundleTemplateId template_id = bundle->bundle_template_id;
    curve_boundary start_boundary{};
    curve_boundary end_boundary{};
    const bool has_start_patch = boundary_for(boundaries, boundary_index, entry.key, true, &start_boundary);
    const bool has_end_patch = boundary_for(boundaries, boundary_index, entry.key, false, &end_boundary);
    const Vec3d start = has_start_patch ? start_boundary.point : entry.endpoint_a;
    const Vec3d end = has_end_patch ? end_boundary.point : entry.endpoint_b;
    ++out.stats.curve_builds;
    if (section.source_curve_index >= source_curves.size()) {
      continue;
    }
    const DetailCurve& source_curve = source_curves[section.source_curve_index];
    const double start_u = has_start_patch ? start_boundary.source_u : 0.0;
    const double end_u = has_end_patch ? end_boundary.source_u : 1.0;
    std::vector<Vec3d> body_samples = trimmed_source_curve_samples(source_curve, start_u, end_u);
    if (body_samples.size() < 2) {
      continue;
    }
    const Vec3d start_param_tangent = source_curve.EvaluateTangent(start_u);
    const Vec3d end_param_tangent = source_curve.EvaluateTangent(end_u);
    const Vec3d start_outward_tangent = start_param_tangent;
    const Vec3d end_outward_tangent = ScaleVec(end_param_tangent, -1.0);
    if (curve_boundary* boundary = mutable_boundary_for(&boundaries, boundary_index, entry.key, true);
        boundary != nullptr) {
      boundary->tangent = start_outward_tangent;
    }
    if (curve_boundary* boundary = mutable_boundary_for(&boundaries, boundary_index, entry.key, false);
        boundary != nullptr) {
      boundary->tangent = end_outward_tangent;
    }

    VisualCurvePart body{};
    body.kind = VisualCurvePartKind::kEdgeBody;
    body.source_edge_id = edge_bundle->edge_id;
    body.source_span_id = entry.key.logical_span_id;
    body.source_bundle_id = span->bundle_id;
    body.bundle_template_id = template_id;
    body.lane_index = binding->lane_index;
    body.has_section_key = true;
    body.section_key = entry.key;
    body.cable_run_id = run_id_for_section(cable_runs, entry.key);
    body.endpoint_a_pole_type_id = entry.endpoint_a_pole_type_id;
    body.endpoint_b_pole_type_id = entry.endpoint_b_pole_type_id;
    body.endpoint_a_band_id = entry.endpoint_a_band_id;
    body.endpoint_b_band_id = entry.endpoint_b_band_id;
    body.boundary_a = start;
    body.boundary_b = end;
    body.tangent_a = start_outward_tangent;
    body.tangent_b = end_outward_tangent;
    body.sag_method = VisualCurveSagMethod::kParabolic;
    body.sag_m = source_curve.sag_amplitude_m;
    copy_span_appearance(state, entry.key.logical_span_id, &body);
    body.samples = std::move(body_samples);
    body.bounds = curve_part_bounds(body.samples);
    if (!body.samples.empty() && finite_point(body.samples.front()) && finite_point(body.samples.back())) {
      if (const SpanRuntimeState* runtime =
              state.view().find_span_runtime_state(entry.key.logical_span_id);
          runtime != nullptr) {
        body.source_version = body_source_version(runtime->data_version, start_u, end_u);
      }
      out.parts.push_back(std::move(body));
    }
  }

  for (const source_lead_spec& spec : source_lead_specs) {
    curve_boundary branch_boundary = spec.branch_boundary;
    (void)boundary_for(boundaries, boundary_index,
                       spec.endpoint.section_key, spec.endpoint.is_start,
                       &branch_boundary);
    VisualCurvePart lead{};
    lead.kind = VisualCurvePartKind::kLead;
    lead.source_node_id = spec.endpoint.node_id;
    lead.source_edge_id = spec.endpoint.edge_id;
    lead.source_span_id = spec.endpoint.section_key.logical_span_id;
    lead.source_bundle_id = spec.endpoint.bundle_id;
    lead.bundle_template_id = spec.endpoint.bundle_template_id;
    lead.lane_index = spec.endpoint.lane_index;
    add_unique_incident(spec.endpoint.source_projection.source_edge_id, &lead.incident_edge_ids);
    add_unique_incident(spec.endpoint.edge_id, &lead.incident_edge_ids);
    std::sort(lead.incident_edge_ids.begin(), lead.incident_edge_ids.end());
    lead.boundary_a = spec.source_point;
    lead.boundary_b = branch_boundary.point;
    lead.tangent_a = spec.source_tangent;
    lead.tangent_b = branch_boundary.tangent;
    lead.attachment_point = spec.source_point;
    lead.has_attachment_point = true;
    lead.passes_attachment_point = true;
    lead.section_count = 1;
    lead.has_section_key = true;
    lead.section_key = spec.endpoint.section_key;
    lead.cable_run_id = run_id_for_section(cable_runs, spec.endpoint.section_key);
    copy_span_appearance(state, spec.endpoint.section_key.logical_span_id, &lead);
    lead.source_version = hash_combine(
        span_source_version(state, spec.endpoint.section_key.logical_span_id),
        span_source_version(state, spec.source_span_id));
    append_patch_section(lead.boundary_a, lead.tangent_a, lead.boundary_b, lead.tangent_b,
                         true, &lead.bezier_control_points, &lead.samples);
    lead.bounds = curve_part_bounds(lead.samples);
    if (lead.samples.size() >= 2 && finite_point(lead.samples.front()) &&
        finite_point(lead.samples.back())) {
      out.parts.push_back(std::move(lead));
    }
  }

  SpanVisualAssemblyEndpointMap assembly_endpoints{};
  assembly_endpoints.reserve(placed.entries.size());
  for (const SpanLayoutEntry& entry : placed.entries) {
    assembly_endpoints.emplace(
        entry.span_id,
        SpanVisualAssemblyEndpoints{entry.start.endpoint_world, entry.end.endpoint_world});
  }
  for (const curve_patch_spec& spec : patch_specs) {
    curve_boundary a_boundary{};
    curve_boundary b_boundary{};
    if (!boundary_for(boundaries, boundary_index, spec.a.section_key, spec.a.is_start, &a_boundary) ||
        !boundary_for(boundaries, boundary_index, spec.b.section_key, spec.b.is_start, &b_boundary)) {
      fail("backbone internal: patch boundary is missing");
      return result;
    }
    const Vec3d incoming = ScaleVec(a_boundary.tangent, -1.0);
    const Vec3d outgoing = b_boundary.tangent;

    VisualCurvePart patch{};
    patch.kind = VisualCurvePartKind::kNodePatch;
    patch.node_patch_classification = NodePatchClassification::kSimpleContinuous;
    patch.source_node_id = spec.key.node_id;
    patch.source_bundle_id = spec.a.bundle_id;
    patch.bundle_template_id = spec.key.bundle_template_id;
    patch.lane_index = spec.key.lane_index;
    add_unique_incident(spec.a.edge_id, &patch.incident_edge_ids);
    add_unique_incident(spec.b.edge_id, &patch.incident_edge_ids);
    std::sort(patch.incident_edge_ids.begin(), patch.incident_edge_ids.end());
    patch.boundary_a = a_boundary.point;
    patch.boundary_b = b_boundary.point;
    patch.tangent_a = a_boundary.tangent;
    patch.tangent_b = b_boundary.tangent;
    patch.attachment_point = spec.attachment_point;
    patch.has_attachment_point = true;
    patch.passes_attachment_point = false;
    patch.section_count = 1;
    const CableRunId a_run_id = run_id_for_section(cable_runs, spec.a.section_key);
    const CableRunId b_run_id = run_id_for_section(cable_runs, spec.b.section_key);
    patch.cable_run_id = a_run_id == b_run_id ? a_run_id : 0;
    if (patch.cable_run_id == 0) {
      out.diagnostics.push_back({spec.key.node_id, spec.a.section_key.logical_span_id,
                                 spec.key.bundle_template_id, spec.key.lane_index,
                                 "node patch cable run mismatch"});
    }
    copy_span_appearance(state, spec.a.section_key.logical_span_id, &patch);
    patch.source_version = std::max(span_source_version(state, spec.a.section_key.logical_span_id),
                                    span_source_version(state, spec.b.section_key.logical_span_id));
    const CrossingSlack slack = crossing_slack(state, patch);
    append_patch_section(a_boundary.point, incoming, b_boundary.point, outgoing, true,
                         &patch.bezier_control_points, &patch.samples, slack.turn_rad);
    hang_crossing(slack, &patch.samples);
    if (const Pole* pole = pole_for_saved_node(state, spec.key.node_id); pole != nullptr) {
      const PoleFrame frame = BuildPoleFrame(pole->world_transform, 0);
      const double height = Dot(patch.attachment_point - frame.origin, frame.up);
      clear_pole_shaft(patch.samples, frame, state.view().pole_radius_at_height_m(*pole, height) + patch.wire_radius_m);
    }
    patch.bounds = curve_part_bounds(patch.samples);
    out.parts.push_back(std::move(patch));
  }
  // Endpoint ownership is known before display offsets are applied. A member's
  // lateral distance from its logical endpoint is not a continuity signal.
  for (auto& ep : endpoints) {
    if (!ep.section_key.is_base() || !ep.has_curve_tangent || ep.source_projection.valid() ||
        (ep.continuation_span_id != kInvalidObjectId && ep.jumper_peer_port_id == kInvalidObjectId)) continue;
    const auto& tpl = state.view().bundle_templates().at(ep.bundle_template_id);
    if (tpl.category == ConnectionCategory::kHighVoltage &&
        tpl.endpoint_fixture_assembly_id != kInvalidModelAssemblyTemplateId && pole_for_saved_node(state, ep.node_id))
      ep.grip_distance_m = std::min(0.48, ep.span_length_m * 0.12);
  }
  RouteMemberCounts member_counts;
  const auto current = state.view();
  for (const auto& route : current.backbone_bundle_variations()) {
    for (const auto& instance : route.instances) {
      if (auto count = route_member_count(current, instance.bundle_id))
        member_counts.emplace(instance.bundle_id, *count);
    }
  }
  apply_span_visual_assemblies(state, member_counts, assembly_endpoints, &out);
  const auto takeoffs = fit_midspan_branches(state, source_lead_specs, out);
  // Every caller saves its models before drawing, so the saved cache is the one
  // placement these wires may read; assembling a second one here would copy the
  // whole world on every edit. These wires look their fittings up by key, so the
  // cache is read as it stands rather than put in order first.
  append_pole_decoration_curves(state, endpoints, affected_nodes,
                                state.view().cache_state().visual_model_instance_cache, &out);
  const auto seats = add_span_equipment(state, endpoints, source_curves, takeoffs, out);
  std::vector<ObjectId> emitted_jumper_ports{};
  for (const curve_endpoint_ref& endpoint : endpoints) {
    if (endpoint.port_id == kInvalidObjectId || endpoint.jumper_peer_port_id == kInvalidObjectId ||
        std::find(emitted_jumper_ports.begin(), emitted_jumper_ports.end(), endpoint.port_id) !=
            emitted_jumper_ports.end()) {
      continue;
    }
    const auto peer = std::find_if(endpoints.begin(), endpoints.end(), [&](const curve_endpoint_ref& candidate) {
      return candidate.port_id == endpoint.jumper_peer_port_id &&
             candidate.jumper_peer_port_id == endpoint.port_id && candidate.node_id == endpoint.node_id &&
             candidate.bundle_template_id == endpoint.bundle_template_id;
    });
    if (peer == endpoints.end() || endpoint.port_id > peer->port_id) {
      continue;
    }

    VisualCurvePart jumper_part{};
    jumper_part.kind = VisualCurvePartKind::kJumper;
    jumper_part.source_node_id = endpoint.node_id;
    jumper_part.source_bundle_id = endpoint.bundle_id;
    jumper_part.bundle_template_id = endpoint.bundle_template_id;
    jumper_part.lane_index = endpoint.lane_index;
    add_unique_incident(endpoint.edge_id, &jumper_part.incident_edge_ids);
    add_unique_incident(peer->edge_id, &jumper_part.incident_edge_ids);
    std::sort(jumper_part.incident_edge_ids.begin(), jumper_part.incident_edge_ids.end());
    jumper_part.boundary_a = endpoint.point;
    jumper_part.boundary_b = peer->point;
    const Vec3d start_direction = ScaleVec(endpoint.away_from_node, -1.0);
    const Vec3d end_direction = peer->away_from_node;
    jumper_part.tangent_a = start_direction;
    jumper_part.tangent_b = ScaleVec(end_direction, -1.0);
    jumper_part.section_count = 1;
    copy_span_appearance(state, endpoint.section_key.logical_span_id, &jumper_part);
    jumper_part.source_version = std::max(span_source_version(state, endpoint.section_key.logical_span_id),
                                          span_source_version(state, peer->section_key.logical_span_id));
    const auto &bundle = state.view().bundle_templates().at(endpoint.bundle_template_id);
    const auto *pole = pole_for_saved_node(state, endpoint.node_id);
    const auto first = seats.find(endpoint.port_id);
    const auto second = seats.find(peer->port_id);
    if (first != seats.end() || second != seats.end()) {
      if (!pole || first == seats.end() || second == seats.end() || first->second.size() != second->second.size()) {
        fail("backbone internal: jumper grip members disagree");
        return result;
      }
      jumper_part.section_count = first->second.size();
      for (std::size_t i = 0; i < jumper_part.section_count; ++i) {
        jumper_part.section_key.instance_index = i;
        const auto& a = first->second[i];
        const auto& b = second->second[i];
        const auto& cable = state.view().cable_templates().at(bundle.cable_template_id);
        const double chord = Length(b.point - a.point);
        const double rise = b.point.z - a.point.z;
        const double peak = 0.5 + 0.25 * std::clamp(rise / std::max(chord * 0.5, kLengthToleranceM), -1.0, 1.0);
        const Vec3d bow = ScaleVec(WorldUp(), std::min(cable.connection_slack_m, chord * 0.5));
        jumper_part.samples = connection_bend(a.point, ScaleVec(a.tangent, -1), b.point, b.tangent, cable, bow, peak);
        const PoleFrame frame = BuildPoleFrame(pole->world_transform, 0);
        const double height = Dot(a.point - frame.origin, frame.up);
        clear_pole_shaft(jumper_part.samples, frame, state.view().pole_radius_at_height_m(*pole, height) + jumper_part.wire_radius_m);
        set_path(jumper_part, std::move(jumper_part.samples));
        out.parts.push_back(jumper_part);
      }
    } else {
      append_patch_section(jumper_part.boundary_a, start_direction, jumper_part.boundary_b, end_direction, true,
                           &jumper_part.bezier_control_points, &jumper_part.samples);
      if (jumper_part.samples.size() < 2 || !finite_point(jumper_part.samples.front()) ||
          !finite_point(jumper_part.samples.back())) continue;
      append_connection_members(member_counts, bundle.span_visual_assembly, jumper_part, &out.parts);
    }
    emitted_jumper_ports.push_back(endpoint.port_id);
    emitted_jumper_ports.push_back(peer->port_id);
  }
  if (!changed_spans.empty()) {
    if (scope != nullptr) {
      // The caller puts this share into the cache, so nothing re-sorts the world.
      scope->changed_spans = changed_spans;
      scope->affected_nodes = affected_nodes;
      scope->met_spans = met_spans;
      result.value = affected_visual_parts(std::move(out), changed_spans, affected_nodes);
      result.ok = true;
      return result;
    }
    result.value = merge_visual_changes(
        state, std::move(out), changed_spans, affected_nodes);
    result.ok = true;
    return result;
  }
  sort_visual_parts(&out);
  result.value = std::move(out);
  result.ok = true;
  return result;
}

VisualCurvePartCache visual_parts_share(VisualCurvePartCache* cache,
                                       const std::unordered_set<ObjectId>& changed_spans,
                                       const std::unordered_set<ObjectId>& affected_nodes) {
  VisualCurvePartCache out{};
  if (cache == nullptr) return out;
  for (std::size_t slot : part_slots_for(cache, changed_spans, affected_nodes)) {
    out.parts.push_back(read_part(*cache, slot));
  }
  for (const VisualCurveDiagnostic& diagnostic : cache->diagnostics) {
    if (visual_diagnostic_touches(diagnostic, changed_spans, affected_nodes)) {
      out.diagnostics.push_back(diagnostic);
    }
  }
  // Put back by the same call that overwrote them.
  out.stats = cache->stats;
  return out;
}

VisualCurvePartCache affected_visual_parts(VisualCurvePartCache rebuilt,
                                          const std::unordered_set<ObjectId>& changed_spans,
                                          const std::unordered_set<ObjectId>& affected_nodes) {
  rebuilt.parts.erase(std::remove_if(rebuilt.parts.begin(), rebuilt.parts.end(),
                                     [&](const VisualCurvePart& part) {
                                       return !visual_part_touches(part, changed_spans,
                                                                   affected_nodes);
                                     }),
                      rebuilt.parts.end());
  rebuilt.diagnostics.erase(
      std::remove_if(rebuilt.diagnostics.begin(), rebuilt.diagnostics.end(),
                     [&](const VisualCurveDiagnostic& diagnostic) {
                       return !visual_diagnostic_touches(diagnostic, changed_spans,
                                                         affected_nodes);
                     }),
      rebuilt.diagnostics.end());
  sort_visual_parts(&rebuilt);
  return rebuilt;
}

void drop_span_visual_parts(VisualCurvePartCache* cache, ObjectId span_id,
                            VisualPartUpdate* update) {
  if (cache == nullptr) return;
  std::vector<std::size_t> slots{};
  for (std::size_t slot : part_slots_for(cache, {span_id}, {})) {
    if (read_part(*cache, slot).source_span_id == span_id) slots.push_back(slot);
  }
  const auto start = update ? update->removed.size() : 0;
  drop_part_slots(cache, slots, [&](VisualCurvePart part) {
    if (update != nullptr) update->removed.push_back(std::move(part));
  });
  if (update) cancel_intermediate_additions(update->added, update->removed, start, part_key_for);
}

void order_visual_parts(VisualCurvePartCache* cache) {
  if (cache == nullptr || cache->ordered) {
    return;
  }
  sort_visual_parts(cache);
}

void replace_affected_visual_parts(VisualCurvePartCache* cache,
                                   const std::unordered_set<ObjectId>& changed_spans,
                                   const std::unordered_set<ObjectId>& affected_nodes,
                                   VisualCurvePartCache rebuilt,
                                   VisualPartUpdate* update,
                                   VisualCurvePartCache* taken) {
  if (cache == nullptr) {
    return;
  }
  const auto start = update ? update->removed.size() : 0;
  // What the edit redrew is looked up, so a click does not read every part that
  // stands: what goes is handed to the viewer and to what puts the edit back.
  drop_part_slots(cache, part_slots_for(cache, changed_spans, affected_nodes),
                  [&](VisualCurvePart part) {
                    if (taken != nullptr) taken->parts.push_back(part);
                    if (update != nullptr) update->removed.push_back(std::move(part));
                  });
  if (update != nullptr) {
    cancel_intermediate_additions(update->added, update->removed, start, part_key_for);
    update->added.insert(update->added.end(), rebuilt.parts.begin(), rebuilt.parts.end());
  }
  if (!rebuilt.parts.empty()) {
    for (VisualCurvePart& part : rebuilt.parts) append_visual_part(cache, std::move(part));
    cache->ordered = false;
  }
  std::size_t diagnostic_write = 0;
  for (std::size_t read = 0; read < cache->diagnostics.size(); ++read) {
    VisualCurveDiagnostic& diagnostic = cache->diagnostics[read];
    if (visual_diagnostic_touches(diagnostic, changed_spans, affected_nodes)) {
      if (taken != nullptr) taken->diagnostics.push_back(diagnostic);
      continue;
    }
    if (diagnostic_write != read) cache->diagnostics[diagnostic_write] = std::move(diagnostic);
    diagnostic_write += 1;
  }
  cache->diagnostics.resize(diagnostic_write);
  cache->diagnostics.insert(cache->diagnostics.end(),
                            std::make_move_iterator(rebuilt.diagnostics.begin()),
                            std::make_move_iterator(rebuilt.diagnostics.end()));
  if (taken != nullptr) taken->stats = cache->stats;
  cache->stats = rebuilt.stats;
}

} // namespace city::wire::generation::backbone
