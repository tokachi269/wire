#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/coord_utils.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "../collection_utils.hpp"
#include "internal_services.hpp"
#include "port_placement.hpp"
#include "../generation/support_policy.hpp"
#include "../generation/backbone/emit_shared.hpp"
#include "../generation/backbone/model_assembly.hpp"
#include "../generation/backbone/row_representation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace city::wire {

namespace {

constexpr PoleTypeId kDistributionPoleType = 1;
constexpr PoleTypeId kCommunicationPoleType = 2;

std::uint64_t mix_u64(std::uint64_t x) {
  x += 0x9E3779B97F4A7C15ull;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
  return x ^ (x >> 31);
}

double unit_random_from_u64(std::uint64_t x) {
  constexpr double kInv = 1.0 / static_cast<double>(1ull << 53);
  return static_cast<double>((x >> 11) & ((1ull << 53) - 1)) * kInv;
}

double deterministic_pole_tilt_factor(ObjectId pole_id) {
  return unit_random_from_u64(mix_u64(static_cast<std::uint64_t>(pole_id) ^ 0x54D3C92F7A6B1E29ull));
}

void append_unique_ids(std::vector<ObjectId>* target, const std::vector<ObjectId>& source) {
  if (target == nullptr) return;
  for (ObjectId id : source) {
    if (id == kInvalidObjectId) continue;
    if (std::find(target->begin(), target->end(), id) == target->end()) {
      target->push_back(id);
    }
  }
}

void append_plan(UpdatePlan* target, const UpdatePlan& source) {
  if (target == nullptr) return;
  append_unique_ids(&target->affected.poles, source.affected.poles);
  append_unique_ids(&target->affected.ports, source.affected.ports);
  append_unique_ids(&target->affected.spans, source.affected.spans);
  append_unique_ids(&target->affected.edges, source.affected.edges);
  target->plan_ms += source.plan_ms;
}

double deterministic_pole_tilt_azimuth_deg(ObjectId pole_id) {
  return unit_random_from_u64(mix_u64(static_cast<std::uint64_t>(pole_id) ^ 0xA1937465C4FB2D81ull)) * 360.0;
}

Vec3d unit_xy_from_azimuth_deg(double azimuth_deg) {
  constexpr double kPi = 3.14159265358979323846;
  const double azimuth_rad = azimuth_deg * (kPi / 180.0);
  return {std::cos(azimuth_rad), std::sin(azimuth_rad), 0.0};
}

Vec3d tilt_euler_xy_from_local_polar_deg(double tilt_deg, double local_azimuth_deg) {
  constexpr double kPi = 3.14159265358979323846;
  const double tilt_rad = std::clamp(tilt_deg, 0.0, 89.0) * (kPi / 180.0);
  const double azimuth_rad = local_azimuth_deg * (kPi / 180.0);
  const double hx = std::sin(tilt_rad) * std::cos(azimuth_rad);
  const double hy = std::sin(tilt_rad) * std::sin(azimuth_rad);
  const double tilt_x_rad = -std::asin(std::clamp(hy, -1.0, 1.0));
  const double cos_x = std::max(kLengthToleranceM, std::cos(tilt_x_rad));
  const double tilt_y_rad = std::asin(std::clamp(hx / cos_x, -1.0, 1.0));
  return {tilt_x_rad * (180.0 / kPi), tilt_y_rad * (180.0 / kPi), 0.0};
}

struct PoleTiltResolution {
  double magnitude_deg = 0.0;
  Vec3d rotation_euler_xy_deg{};
};

PoleTiltResolution resolve_pole_tilt_from_pull(ObjectId pole_id, double max_tilt_deg, double layout_yaw_deg,
                                               const Vec3d& pull_world_dir, std::size_t incident_span_count) {
  const double clamped_max_tilt_deg = std::clamp(max_tilt_deg, 0.0, 45.0);
  const double random_tilt_factor = deterministic_pole_tilt_factor(pole_id);
  const Vec3d random_world_dir = unit_xy_from_azimuth_deg(deterministic_pole_tilt_azimuth_deg(pole_id));
  Vec3d resolved_pull = pull_world_dir;
  resolved_pull.z = 0.0;
  Vec3d tilt_world_dir = random_world_dir;
  double pull_strength = 0.0;
  if (incident_span_count > 0) {
    pull_strength = std::clamp(Length(resolved_pull) / static_cast<double>(incident_span_count), 0.0, 1.0);
  }
  if (NormalizeXY(&resolved_pull)) {
    const double pull_bias = 0.60 + 0.25 * pull_strength;
    tilt_world_dir = ScaleVec(resolved_pull, pull_bias) + ScaleVec(random_world_dir, 1.0 - pull_bias);
    if (!NormalizeXY(&tilt_world_dir)) {
      tilt_world_dir = resolved_pull;
    }
  }
  const double applied_tilt_scale = (incident_span_count > 0) ? (0.20 + 0.80 * pull_strength) : 1.0;
  const double applied_tilt_deg = clamped_max_tilt_deg * random_tilt_factor * applied_tilt_scale;
  const double local_azimuth_deg = NormalizeYawDeg(YawDegFromXY(tilt_world_dir) - layout_yaw_deg);
  return {applied_tilt_deg, tilt_euler_xy_from_local_polar_deg(applied_tilt_deg, local_azimuth_deg)};
}

ConnectionCategory port_layer_to_category(PortLayer layer) {
  switch (layer) {
  case PortLayer::kHighVoltage:
    return ConnectionCategory::kHighVoltage;
  case PortLayer::kLowVoltage:
    return ConnectionCategory::kLowVoltage;
  case PortLayer::kCommunication:
    return ConnectionCategory::kCommunication;
  case PortLayer::kOptical:
    return ConnectionCategory::kOptical;
  case PortLayer::kDrop:
    return ConnectionCategory::kDrop;
  default:
    return ConnectionCategory::kLowVoltage;
  }
}

PortLayer span_layer_to_port_layer(SpanLayer layer) {
  switch (layer) {
  case SpanLayer::kHighVoltage:
    return PortLayer::kHighVoltage;
  case SpanLayer::kLowVoltage:
    return PortLayer::kLowVoltage;
  case SpanLayer::kCommunication:
    return PortLayer::kCommunication;
  case SpanLayer::kOptical:
    return PortLayer::kOptical;
  case SpanLayer::kDrop:
    return PortLayer::kDrop;
  default:
    return PortLayer::kUnknown;
  }
}

ConnectionCategory span_layer_to_category(SpanLayer layer) {
  switch (layer) {
  case SpanLayer::kHighVoltage:
    return ConnectionCategory::kHighVoltage;
  case SpanLayer::kLowVoltage:
    return ConnectionCategory::kLowVoltage;
  case SpanLayer::kCommunication:
    return ConnectionCategory::kCommunication;
  case SpanLayer::kOptical:
    return ConnectionCategory::kOptical;
  case SpanLayer::kDrop:
    return ConnectionCategory::kDrop;
  default:
    return ConnectionCategory::kLowVoltage;
  }
}

int role_score_for_context(SlotRole role, ConnectionContext context) {
  switch (context) {
  case ConnectionContext::kTrunkContinue:
  case ConnectionContext::kCornerPass:
    if (role == SlotRole::kTrunkPreferred)
      return 120;
    if (role == SlotRole::kNeutral)
      return 40;
    return 0;
  case ConnectionContext::kBranchAdd:
    if (role == SlotRole::kBranchPreferred)
      return 120;
    if (role == SlotRole::kNeutral)
      return 20;
    if (role == SlotRole::kTrunkPreferred)
      return 10;
    return 0;
  case ConnectionContext::kDropAdd:
    if (role == SlotRole::kDropPreferred)
      return 120;
    if (role == SlotRole::kNeutral)
      return 10;
    return 0;
  default:
    return 0;
  }
}

using detail::append_unique;

void append_change_set(ChangeSet& dst, const ChangeSet& src) {
  append_unique(dst.created_ids, src.created_ids);
  append_unique(dst.updated_ids, src.updated_ids);
  append_unique(dst.deleted_ids, src.deleted_ids);
}

Vec3d local_to_world_on_pole(const Transformd& tf, double yaw_deg, const Vec3d& local) {
  return LocalPointToWorld(BuildPoleFrame(tf, yaw_deg), local);
}

bool port_band_equals(const PortPlacementBand& a, const PortPlacementBand& b) {
  const auto same_double = [](double lhs, double rhs) { return std::abs(lhs - rhs) <= kStrictLengthToleranceM; };
  return a.band_id == b.band_id && a.category == b.category && a.layer == b.layer && a.side == b.side &&
         a.role == b.role && same_double(a.lateral_center_m, b.lateral_center_m) &&
         same_double(a.lateral_min_m, b.lateral_min_m) && same_double(a.lateral_max_m, b.lateral_max_m) &&
         same_double(a.height_center_m, b.height_center_m) && same_double(a.height_min_m, b.height_min_m) &&
         same_double(a.height_max_m, b.height_max_m) && a.priority == b.priority &&
         same_double(a.min_spacing_m, b.min_spacing_m) && a.allow_multiple == b.allow_multiple &&
         a.overflow_policy == b.overflow_policy && a.enabled == b.enabled;
}

bool anchor_slot_equals(const AnchorSlotTemplate& a, const AnchorSlotTemplate& b) {
  const auto same_double = [](double lhs, double rhs) { return std::abs(lhs - rhs) <= kStrictLengthToleranceM; };
  return a.slot_id == b.slot_id && a.usage == b.usage && same_double(a.local_position.x, b.local_position.x) &&
         same_double(a.local_position.y, b.local_position.y) && same_double(a.local_position.z, b.local_position.z) &&
         a.priority == b.priority && a.enabled == b.enabled;
}

bool pole_type_definition_equals(const PoleTypeDefinition& a, const PoleTypeDefinition& b) {
  if (a.id != b.id || a.name != b.name || a.description != b.description ||
      std::abs(a.default_height_m - b.default_height_m) > kStrictLengthToleranceM ||
      std::abs(a.radius_base_m - b.radius_base_m) > kStrictLengthToleranceM ||
      std::abs(a.radius_top_m - b.radius_top_m) > kStrictLengthToleranceM ||
      a.pole_visual_assembly_id != b.pole_visual_assembly_id || a.port_bands.size() != b.port_bands.size() ||
      a.anchor_slots.size() != b.anchor_slots.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.port_bands.size(); ++i) {
    if (!port_band_equals(a.port_bands[i], b.port_bands[i])) {
      return false;
    }
  }
  for (std::size_t i = 0; i < a.anchor_slots.size(); ++i) {
    if (!anchor_slot_equals(a.anchor_slots[i], b.anchor_slots[i])) {
      return false;
    }
  }
  return true;
}

bool vec3_equals(const Vec3d& a, const Vec3d& b) {
  return std::abs(a.x - b.x) <= kStrictLengthToleranceM && std::abs(a.y - b.y) <= kStrictLengthToleranceM &&
         std::abs(a.z - b.z) <= kStrictLengthToleranceM;
}

bool frame_equals(const Frame3d& a, const Frame3d& b) {
  return vec3_equals(a.origin, b.origin) && vec3_equals(a.forward, b.forward) &&
         vec3_equals(a.right, b.right) && vec3_equals(a.up, b.up);
}

bool port_band_placement_only_change(const PortPlacementBand& a, const PortPlacementBand& b) {
  return a.band_id == b.band_id && a.category == b.category && frame_equals(a.local_direction, b.local_direction) &&
         a.layer == b.layer && a.side == b.side && a.role == b.role && a.priority == b.priority &&
         std::abs(a.min_spacing_m - b.min_spacing_m) <= kStrictLengthToleranceM && a.allow_multiple == b.allow_multiple &&
         a.overflow_policy == b.overflow_policy && a.enabled == b.enabled;
}

bool pole_type_placement_only_change(const PoleTypeDefinition& before, const PoleTypeDefinition& after) {
  if (before.id != after.id || before.port_bands.size() != after.port_bands.size() ||
      before.anchor_slots.size() != after.anchor_slots.size()) {
    return false;
  }
  for (std::size_t i = 0; i < before.anchor_slots.size(); ++i) {
    if (!anchor_slot_equals(before.anchor_slots[i], after.anchor_slots[i])) {
      return false;
    }
  }
  for (std::size_t i = 0; i < before.port_bands.size(); ++i) {
    if (!port_band_placement_only_change(before.port_bands[i], after.port_bands[i])) {
      return false;
    }
  }
  return true;
}

} // namespace

CoreState::CoreState() {
  register_default_pole_types();
  register_default_cable_templates();
  register_default_bundle_templates();
  register_default_attachment_templates();
}

EditResult<ObjectId> CoreState::AddPole(const Transformd& world_transform, double height_m, std::string_view name,
                                        PoleKind kind, PlacementMode placement_mode) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddPole(world_transform, height_m, name, kind, placement_mode); });
  }
  EditResult<ObjectId> result;
  if (height_m <= 0.0) {
    result.error = "core invalid input: pole height must be > 0";
    return result;
  }

  Pole pole{};
  pole.id = identity_.id_generator.next();
  pole.display_id = next_display_id("P");
  pole.name = std::string(name);
  pole.world_transform = world_transform;
  pole.height_m = height_m;
  pole.kind = kind;
  pole.pole_type_id = kInvalidPoleTypeId;
  apply_pole_placement_mode(pole, placement_mode);
  authoritative_.edit_state.poles.insert(pole);

  result.ok = true;
  result.value = pole.id;
  result.change_set.created_ids.push_back(pole.id);
  return result;
}

EditResult<ObjectId> CoreState::AddPort(ObjectId owner_pole_id, const Vec3d& world_position, PortKind kind,
                                        PortLayer layer) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddPort(owner_pole_id, world_position, kind, layer); });
  }
  return AddPort(owner_pole_id, world_position, kind, layer, Frame3d{});
}

EditResult<ObjectId> CoreState::AddPort(ObjectId owner_pole_id, const Vec3d& world_position, PortKind kind,
                                        PortLayer layer, const Frame3d& direction) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddPort(owner_pole_id, world_position, kind, layer, direction); });
  }
  EditResult<ObjectId> result;
  if (owner_pole_id != kInvalidObjectId && authoritative_.edit_state.poles.find(owner_pole_id) == nullptr) {
    result.error = "core invalid input: owner pole does not exist";
    return result;
  }

  Port port{};
  port.id = identity_.id_generator.next();
  port.display_id = next_display_id("PT");
  port.owner_pole_id = owner_pole_id;
  port.world_position = world_position;
  port.kind = kind;
  port.layer = layer;
  port.direction = direction;
  port.category = port_layer_to_category(layer);
  port.template_layer = generation::detail::TemplateLayerForCategory(port.category);
  port.template_side = SlotSide::kCenter;
  port.template_role = SlotRole::kNeutral;
  port.generated_from_template = false;
  port.generated_by_rule = false;
  port.placement_context = ConnectionContext::kTrunkContinue;
  port.angle_correction_applied = false;
  port.side_scale_applied = 1.0;
  apply_port_position_mode(port, PortPositionMode::kAuto, PortPlacementSourceKind::kGenerated);
  authoritative_.edit_state.ports.insert(port);
  if (owner_pole_id != kInvalidObjectId) {
    index_add(runtime_.relation_index.ports_by_pole, owner_pole_id, port.id);
  }

  result.ok = true;
  result.value = port.id;
  result.change_set.created_ids.push_back(port.id);
  return result;
}

EditResult<ObjectId> CoreState::AddAnchor(ObjectId owner_pole_id, const Vec3d& world_position,
                                          AnchorSupportKind support_kind, double support_strength) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddAnchor(owner_pole_id, world_position, support_kind, support_strength); });
  }
  EditResult<ObjectId> result;
  if (owner_pole_id != kInvalidObjectId && authoritative_.edit_state.poles.find(owner_pole_id) == nullptr) {
    result.error = "core invalid input: owner pole does not exist";
    return result;
  }
  if (support_strength <= 0.0) {
    result.error = "core invalid input: support strength must be > 0";
    return result;
  }

  Anchor anchor{};
  anchor.id = identity_.id_generator.next();
  anchor.display_id = next_display_id("A");
  anchor.owner_pole_id = owner_pole_id;
  anchor.world_position = world_position;
  anchor.support_kind = support_kind;
  anchor.support_strength = support_strength;
  authoritative_.edit_state.anchors.insert(anchor);
  if (owner_pole_id != kInvalidObjectId) {
    index_add(runtime_.relation_index.anchors_by_pole, owner_pole_id, anchor.id);
  }

  result.ok = true;
  result.value = anchor.id;
  result.change_set.created_ids.push_back(anchor.id);
  return result;
}

EditResult<ObjectId> CoreState::AddBundle(int conductor_count, double phase_spacing_m,
                                          BundleTemplateId bundle_template_id,
                                          bool placement_explicit, double height_m, double lateral_m,
                                          double spacing_override_m,
                                          std::uint64_t placement_key) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddBundle(conductor_count, phase_spacing_m, bundle_template_id, placement_explicit, height_m, lateral_m, spacing_override_m, placement_key); });
  }
  EditResult<ObjectId> result;
  if (conductor_count <= 0) {
    result.error = "core invalid input: conductor count must be > 0";
    return result;
  }
  if (phase_spacing_m <= 0.0) {
    result.error = "core invalid input: phase spacing must be > 0";
    return result;
  }
  if (!std::isfinite(height_m) || !std::isfinite(lateral_m) ||
      !std::isfinite(spacing_override_m) || spacing_override_m < 0.0) {
    result.error = "core invalid input: bundle placement offsets must be finite";
    return result;
  }

  Bundle bundle{};
  bundle.id = identity_.id_generator.next();
  bundle.display_id = next_display_id("B");
  bundle.conductor_count = conductor_count;
  bundle.phase_spacing_m = phase_spacing_m;
  bundle.spacing_override_m = spacing_override_m;
  bundle.placement_explicit = placement_explicit;
  bundle.height_m = height_m;
  bundle.lateral_m = lateral_m;
  bundle.bundle_template_id = bundle_template_id;
  bundle.placement_key = placement_key;
  authoritative_.edit_state.bundles.insert(bundle);

  result.ok = true;
  result.value = bundle.id;
  result.change_set.created_ids.push_back(bundle.id);
  return result;
}


EditResult<ObjectId> CoreState::AddSpan(ObjectId port_a_id, ObjectId port_b_id, SpanKind kind, SpanLayer layer,
                                        ObjectId bundle_id, ObjectId anchor_a_id, ObjectId anchor_b_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddSpan(port_a_id, port_b_id, kind, layer, bundle_id, anchor_a_id, anchor_b_id); });
  }
  EditResult<ObjectId> result;
  const Port* port_a = authoritative_.edit_state.ports.find(port_a_id);
  const Port* port_b = authoritative_.edit_state.ports.find(port_b_id);
  if (port_a == nullptr || port_b == nullptr) {
    result.error = "core invalid input: span ports do not exist";
    return result;
  }
  if (port_a_id == port_b_id) {
    result.error = "core invalid input: span endpoints must be different";
    return result;
  }
  if (has_zero_length(*port_a, *port_b)) {
    result.error = "core invalid input: zero-length span is not allowed";
    return result;
  }
  if (bundle_id != kInvalidObjectId && authoritative_.edit_state.bundles.find(bundle_id) == nullptr) {
    result.error = "core invalid input: bundle does not exist";
    return result;
  }
  if (anchor_a_id != kInvalidObjectId && authoritative_.edit_state.anchors.find(anchor_a_id) == nullptr) {
    result.error = "core invalid input: anchor_a does not exist";
    return result;
  }
  if (anchor_b_id != kInvalidObjectId && authoritative_.edit_state.anchors.find(anchor_b_id) == nullptr) {
    result.error = "core invalid input: anchor_b does not exist";
    return result;
  }

  Span span{};
  span.id = identity_.id_generator.next();
  span.display_id = next_display_id("SP");
  span.port_a_id = port_a_id;
  span.port_b_id = port_b_id;
  span.kind = kind;
  span.layer = layer;
  span.bundle_id = bundle_id;
  span.anchor_a_id = anchor_a_id;
  span.anchor_b_id = anchor_b_id;
  span.reference_length_m = Length(port_b->world_position - port_a->world_position);
  authoritative_.edit_state.spans.insert(span);

  add_span_to_index(span);
  initialize_span_runtime_state(span.id);
  touch_span(span.id, true);

  result.ok = true;
  result.value = span.id;
  result.change_set.created_ids.push_back(span.id);
  return result;
}

EditResult<bool> CoreState::set_span_endpoint_nodes(ObjectId span_id, ObjectId node_a_id, ObjectId node_b_id) {
  EditResult<bool> result{};
  Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span does not exist";
    return result;
  }
  span->endpoint_node_a_id = node_a_id;
  span->endpoint_node_b_id = node_b_id;
  result.ok = true;
  result.value = true;
  return result;
}

EditResult<ObjectId> CoreState::AddAttachment(ObjectId span_id, double t, AttachmentKind kind, double display_offset_m,
                                              AttachmentTemplateId template_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.AddAttachment(span_id, t, kind, display_offset_m, template_id); });
  }
  EditResult<ObjectId> result;
  if (authoritative_.edit_state.spans.find(span_id) == nullptr) {
    result.error = "core invalid input: span does not exist";
    return result;
  }
  if (t < 0.0 || t > 1.0) {
    result.error = "core invalid input: attachment t must be in [0, 1]";
    return result;
  }
  if (template_id == kInvalidAttachmentTemplateId) {
    for (const auto& [candidate_id, attachment_template] : authoritative_.attachment_templates) {
      if (attachment_template.kind == kind) {
        template_id = candidate_id;
        break;
      }
    }
  }
  if (find_attachment_template(template_id) == nullptr) {
    result.error = "core invalid input: attachment template not found";
    return result;
  }

  Attachment attachment{};
  attachment.id = identity_.id_generator.next();
  attachment.display_id = next_display_id("AT");
  attachment.span_id = span_id;
  attachment.template_id = template_id;
  attachment.t = t;
  attachment.kind = kind;
  attachment.display_offset_m = display_offset_m;
  authoritative_.edit_state.attachments.insert(attachment);
  index_add(runtime_.relation_index.attachments_by_span, span_id, attachment.id);
  touch_span(span_id, true);

  result.ok = true;
  result.value = attachment.id;
  result.change_set.created_ids.push_back(attachment.id);
  result.change_set.updated_ids.push_back(span_id);
  return result;
}


EditResult<ObjectId> CoreState::MovePole(ObjectId pole_id, const Transformd& new_world_transform) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.MovePole(pole_id, new_world_transform); });
  }
  return reposition_pole(pole_id, new_world_transform, PlacementMode::kManual);
}

EditResult<std::vector<ObjectId>> CoreState::CarryPoles(const std::vector<PoleMove>& moves) {
  EditResult<std::vector<ObjectId>> result{};
  if (const EditResult<bool> drawn = draw_the_rest(); !drawn.ok) {
    result.error = drawn.error;
    return result;
  }
  result.ok = true;
  // What the viewer has yet to read stays in the update, and this adds to it.
  CoreState trial(*this);
  trial.runtime_.redrawn_spans.clear();
  for (const PoleMove& move : moves) {
    const Pole* pole = trial.view().poles().find(move.pole_id);
    if (pole == nullptr ||
        DistanceSquared(pole->world_transform.position, move.position) <= kLengthToleranceM * kLengthToleranceM) {
      continue;
    }
    Transformd carried = pole->world_transform;
    carried.position = move.position;
    CoreState attempt(trial);
    auto moved = attempt.reposition_pole(move.pole_id, carried, pole->placement_mode);
    if (!moved.ok) continue;
    trial = std::move(attempt);
    result.value.push_back(move.pole_id);
    for (ObjectId id : moved.change_set.updated_ids) add_unique_id(result.change_set.updated_ids, id);
  }
  if (result.value.empty()) return result;
  if (!history_.preview) {
    // The versions either side were drawn against the poles where they were.
    for (auto* versions : {&history_.undo, &history_.redo}) {
      if (versions->empty()) continue;
      auto& forward = versions->back().runtime_.visual_part_update;
      forward = {};
      forward.whole_cache = forward.whole_models = true;
    }
  }
  publish_trial_state(trial);
  return result;
}

EditResult<std::vector<ObjectId>> CoreState::SetPoleSurroundings(const std::vector<PoleSurroundings>& surroundings) {
  EditResult<std::vector<ObjectId>> result{};
  auto now = std::make_shared<PoleShareFactors>();
  for (const PoleSurroundings& around : surroundings) {
    for (const auto& [device, times] : around.times_share) {
      if (std::isfinite(times) && times >= 0.0) continue;
      result.error = "core invalid input: a device takes no such share of a pole";
      return result;
    }
    if (!around.times_share.empty()) now->insert_or_assign(around.pole_id, around.times_share);
  }
  result.ok = true;
  const PoleShareFactors& before = *runtime_.pole_share_factors;
  if (*now == before) return result;
  std::vector<ObjectId> other{};
  for (const auto& [id, shares] : *now) {
    const auto was = before.find(id);
    if (was == before.end() || was->second != shares) other.push_back(id);
  }
  for (const auto& [id, shares] : before)
    if (!now->contains(id)) other.push_back(id);
  std::ranges::sort(other);

  VisualPartUpdate waiting = std::exchange(runtime_.visual_part_update, {});
  const auto held = std::exchange(runtime_.pole_share_factors, std::move(now));
  result.value = generation::backbone::poles_to_dress_again(*this, other);
  std::erase_if(result.value, [&](ObjectId id) { return runtime_.undrawn_poles.contains(id); });
  const EditResult<bool> drawn = refresh_model_instances_for_poles(result.value);
  if (!drawn.ok) {
    runtime_.pole_share_factors = held;
    runtime_.visual_part_update = std::move(waiting);
    return {.ok = false, .error = drawn.error};
  }
  if (!history_.preview && !result.value.empty()) {
    if (!history_.undo.empty()) {
      add_visual_part_update(&history_.undo.back().runtime_.visual_part_update, runtime_.visual_part_update);
    }
    if (!history_.redo.empty()) {
      auto& forward = history_.redo.back().runtime_.visual_part_update;
      forward = {};
      forward.whole_cache = forward.whole_models = true;
    }
  }
  add_visual_part_update(&waiting, std::move(runtime_.visual_part_update));
  runtime_.visual_part_update = std::move(waiting);
  return result;
}

EditResult<ObjectId> CoreState::reposition_pole(ObjectId pole_id, const Transformd& new_world_transform,
                                                PlacementMode placement_mode) {
  EditResult<ObjectId> result;
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }

  const Pole old_pole = *pole;
  pole->world_transform = new_world_transform;
  apply_pole_placement_mode(*pole, placement_mode);
  finalize_pole_transform_update(pole_id, old_pole, &result.change_set);
  const EditResult<bool> refreshed =
      refresh_backbone_rows_for_incident_edges(pole_id, &result.change_set);
  if (!refreshed.ok) {
    result.error = refreshed.error;
    return result;
  }
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPole, pole_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }

  result.ok = true;
  result.value = pole_id;
  return result;
}

EditResult<bool> CoreState::apply_pole_tilt_from_pull(ObjectId pole_id, double max_tilt_deg,
                                                      const Vec3d& pull_world_dir,
                                                      std::size_t incident_span_count, ChangeSet* change_set) {
  EditResult<bool> result{};
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }
  const PoleTiltResolution resolved =
      resolve_pole_tilt_from_pull(pole_id, max_tilt_deg, effective_pole_layout_yaw_deg(*pole), pull_world_dir,
                                  incident_span_count);
  if (std::abs(pole->tilt_magnitude_deg - resolved.magnitude_deg) <= kLengthToleranceM &&
      std::abs(pole->world_transform.rotation_euler_deg.x - resolved.rotation_euler_xy_deg.x) <= kLengthToleranceM &&
      std::abs(pole->world_transform.rotation_euler_deg.y - resolved.rotation_euler_xy_deg.y) <= kLengthToleranceM) {
    result.ok = true;
    result.value = false;
    return result;
  }
  pole->tilt_magnitude_deg = resolved.magnitude_deg;
  pole->world_transform.rotation_euler_deg.x = resolved.rotation_euler_xy_deg.x;
  pole->world_transform.rotation_euler_deg.y = resolved.rotation_euler_xy_deg.y;
  if (change_set != nullptr) {
    add_unique_id(change_set->updated_ids, pole_id);
  }
  result.ok = true;
  result.value = true;
  return result;
}

EditResult<bool> CoreState::ApplyPoleTilt(const std::vector<ObjectId>& pole_ids, double max_tilt_deg) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ApplyPoleTilt(pole_ids, max_tilt_deg); });
  }
  EditResult<bool> result;
  std::vector<ObjectId> targets = pole_ids;
  if (targets.empty()) {
    targets.reserve(authoritative_.edit_state.poles.size());
    for (const Pole& pole : authoritative_.edit_state.poles.items()) {
      targets.push_back(pole.id);
    }
  }
  bool changed = false;
  std::vector<ObjectId> changed_poles{};
  for (ObjectId pole_id : targets) {
    Pole* pole = authoritative_.edit_state.poles.find(pole_id);
    if (pole == nullptr) {
      result.error = "core invalid input: pole not found";
      result.ok = false;
      return result;
    }
    const Pole old_pole = *pole;
    Vec3d pull_world_dir{};
    std::unordered_set<ObjectId> seen_spans{};
    std::size_t incident_span_count = 0;
    if (const auto ports_it = runtime_.relation_index.ports_by_pole.find(pole_id);
        ports_it != runtime_.relation_index.ports_by_pole.end()) {
      for (ObjectId port_id : ports_it->second) {
        const auto spans_it = runtime_.connection_index.spans_by_port.find(port_id);
        if (spans_it == runtime_.connection_index.spans_by_port.end()) {
          continue;
        }
        for (ObjectId span_id : spans_it->second) {
          if (!seen_spans.insert(span_id).second) {
            continue;
          }
          const Span* span = authoritative_.edit_state.spans.find(span_id);
          if (span == nullptr) {
            continue;
          }
          const ObjectId other_port_id = (span->port_a_id == port_id) ? span->port_b_id
                                      : (span->port_b_id == port_id ? span->port_a_id : kInvalidObjectId);
          if (other_port_id == kInvalidObjectId) {
            continue;
          }
          const Port* other_port = authoritative_.edit_state.ports.find(other_port_id);
          if (other_port == nullptr) {
            continue;
          }
          Vec3d other_world = other_port->world_position;
          if (other_port->owner_pole_id != kInvalidObjectId) {
            if (const Pole* other_pole = authoritative_.edit_state.poles.find(other_port->owner_pole_id);
                other_pole != nullptr) {
              other_world = other_pole->world_transform.position;
            }
          }
          Vec3d span_dir = other_world - pole->world_transform.position;
          span_dir.z = 0.0;
          if (!NormalizeXY(&span_dir)) {
            continue;
          }
          pull_world_dir = pull_world_dir + span_dir;
          ++incident_span_count;
        }
      }
    }
    const auto applied = apply_pole_tilt_from_pull(pole_id, max_tilt_deg, pull_world_dir, incident_span_count,
                                                   &result.change_set);
    if (!applied.ok) {
      result.error = applied.error;
      result.ok = false;
      return result;
    }
    if (!applied.value) {
      continue;
    }
    finalize_pole_transform_update(pole_id, old_pole, &result.change_set);
    add_unique_id(changed_poles, pole_id);
    changed = true;
  }
  UpdatePlan combined_plan{};
  combined_plan.kind = UpdateKind::kReposition;
  auto append_unique = [](std::vector<ObjectId>* target, const std::vector<ObjectId>& source) {
    for (ObjectId id : source) {
      if (std::find(target->begin(), target->end(), id) == target->end()) {
        target->push_back(id);
      }
    }
  };
  for (ObjectId pole_id : changed_poles) {
    const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPole, pole_id});
    if (!plan.ok) {
      result.error = plan.error;
      return result;
    }
    append_unique(&combined_plan.affected.poles, plan.value.affected.poles);
    append_unique(&combined_plan.affected.ports, plan.value.affected.ports);
    append_unique(&combined_plan.affected.spans, plan.value.affected.spans);
    append_unique(&combined_plan.affected.edges, plan.value.affected.edges);
    combined_plan.plan_ms += plan.value.plan_ms;
  }
  if (!changed_poles.empty()) {
    const auto updated = execute_update_plan(combined_plan);
    if (!updated.ok) {
      result.error = updated.error;
      return result;
    }
  }
  result.ok = true;
  result.value = changed;
  return result;
}

EditResult<ObjectId> CoreState::SetPoleTilt(ObjectId pole_id, double max_tilt_deg) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetPoleTilt(pole_id, max_tilt_deg); });
  }
  EditResult<ObjectId> result;
  const auto apply = ApplyPoleTilt({pole_id}, max_tilt_deg);
  result.ok = apply.ok;
  result.error = apply.error;
  result.change_set = apply.change_set;
  result.value = pole_id;
  return result;
}

EditResult<bool> CoreState::SetAllPoleTilt(double max_tilt_deg) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetAllPoleTilt(max_tilt_deg); });
  }
  return ApplyPoleTilt({}, max_tilt_deg);
}

EditResult<ObjectId> CoreState::MovePort(ObjectId port_id, const Vec3d& new_world_position) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.MovePort(port_id, new_world_position); });
  }
  return SetPortWorldPositionManual(port_id, new_world_position);
}

EditResult<ObjectId> CoreState::SetPortWorldPositionManual(ObjectId port_id, const Vec3d& new_world_position) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetPortWorldPositionManual(port_id, new_world_position); });
  }
  EditResult<ObjectId> result;
  Port* port = authoritative_.edit_state.ports.find(port_id);
  if (port == nullptr) {
    result.error = "core invalid input: port not found";
    return result;
  }
  port->world_position = new_world_position;
  apply_port_position_mode(*port, PortPositionMode::kManual, PortPlacementSourceKind::kManualEdit);
  result.change_set.updated_ids.push_back(port_id);
  touch_connected_spans_from_port(port_id, &result.change_set);
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPort, port_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }
  result.ok = true;
  result.value = port_id;
  return result;
}

EditResult<ObjectId> CoreState::ResetPortPositionToAuto(ObjectId port_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ResetPortPositionToAuto(port_id); });
  }
  EditResult<ObjectId> result;
  Port* port = authoritative_.edit_state.ports.find(port_id);
  if (port == nullptr) {
    result.error = "core invalid input: port not found";
    return result;
  }

  const SavedBackbonePortBinding* backbone_binding = view().backbone_port_binding_for_port(port_id);
  const Pole* owner = port->owner_pole_id == kInvalidObjectId
                          ? nullptr
                          : authoritative_.edit_state.poles.find(port->owner_pole_id);
  const PoleTypeDefinition* owner_type =
      owner == nullptr ? nullptr : find_pole_type(owner->pole_type_id);
  const PortPlacementBand* resolved_band =
      owner_type == nullptr ? nullptr : state_internal::FindPortPlacementBandForPort(*this, *owner_type, *port);
  if (backbone_binding != nullptr && resolved_band == nullptr) {
    result.error = "backbone unsupported: saved placement band is missing from pole type";
    return result;
  }

  bool recomputed = false;
  if (owner != nullptr && resolved_band != nullptr &&
      (port->generated_from_template || backbone_binding != nullptr)) {
    const PortPlacementBand* band_ptr = resolved_band;
          const PoleFrame frame =
              BuildPoleFrame(owner->world_transform,
                             effective_port_layout_yaw_deg(*owner, port->id, port->category));
          const Vec3d current_local = WorldPointToLocal(frame, port->world_position);
          Vec3d adjusted_local{
              0.0,
              std::clamp(current_local.y, band_ptr->lateral_min_m, band_ptr->lateral_max_m),
              std::clamp(current_local.z, band_ptr->height_min_m, band_ptr->height_max_m),
          };
          const bool apply_angle_correction = authoritative_.layout_settings.angle_correction_enabled &&
                                              owner->context.kind == PoleContextKind::kCorner &&
                                              band_ptr->side != SlotSide::kCenter;
          double applied_scale = 1.0;
          if (apply_angle_correction) {
            adjusted_local.y = state_internal::apply_corner_side_scale(
                adjusted_local.y, band_ptr->side, owner->context.corner_turn_sign, owner->context.side_scale);
            if (std::abs(current_local.y) > kLengthToleranceM) {
              applied_scale = std::abs(adjusted_local.y / current_local.y);
            }
          }
          adjusted_local = apply_pole_clearance_to_local(*owner, adjusted_local, band_ptr->side);
          port->world_position =
              local_to_world_on_pole(owner->world_transform,
                                     effective_port_layout_yaw_deg(*owner, port->id, port->category),
                                     adjusted_local);
          port->angle_correction_applied = apply_angle_correction;
          port->side_scale_applied = apply_angle_correction ? applied_scale : 1.0;
          apply_port_position_mode(*port, PortPositionMode::kAuto, PortPlacementSourceKind::kPlacementBand);
          recomputed = true;
  }
  apply_port_position_mode(*port, PortPositionMode::kAuto, port->placement_source);
  if (!recomputed && port->placement_source == PortPlacementSourceKind::kManualEdit) {
    apply_port_position_mode(*port, PortPositionMode::kAuto, PortPlacementSourceKind::kGenerated);
  }

  result.change_set.updated_ids.push_back(port_id);
  touch_connected_spans_from_port(port_id, &result.change_set);
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPort, port_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }
  result.ok = true;
  result.value = port_id;
  return result;
}

EditResult<ObjectId> CoreState::MoveAnchor(ObjectId anchor_id, const Vec3d& new_world_position) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.MoveAnchor(anchor_id, new_world_position); });
  }
  EditResult<ObjectId> result;
  Anchor* anchor = authoritative_.edit_state.anchors.find(anchor_id);
  if (anchor == nullptr) {
    result.error = "core invalid input: anchor not found";
    return result;
  }
  anchor->world_position = new_world_position;
  result.change_set.updated_ids.push_back(anchor_id);
  touch_connected_spans_from_anchor(anchor_id, &result.change_set);
  result.ok = true;
  result.value = anchor_id;
  return result;
}

EditResult<ObjectId> CoreState::SetPoleFlip180(ObjectId pole_id, bool flip_180) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetPoleFlip180(pole_id, flip_180); });
  }
  EditResult<ObjectId> result;
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }
  PoleOrientationOverride next = authoritative_.override_state.pole_orientation_by_pole[pole_id];
  if (!next.base_yaw_deg.has_value()) {
    next.base_yaw_deg = pole->world_transform.rotation_euler_deg.z;
  }
  if (next.flip_180.has_value() && *next.flip_180 == flip_180) {
    result.ok = true;
    result.value = pole_id;
    return result;
  }

  const Pole old_pole = *pole;
  next.flip_180 = flip_180;
  authoritative_.override_state.pole_orientation_by_pole[pole_id] = next;
  finalize_pole_transform_update(pole_id, old_pole, &result.change_set);

  result.ok = true;
  result.value = pole_id;
  return result;
}

EditResult<ObjectId> CoreState::SetPoleManualYawOverride(ObjectId pole_id, double manual_yaw_deg) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetPoleManualYawOverride(pole_id, manual_yaw_deg); });
  }
  EditResult<ObjectId> result;
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }
  if (!std::isfinite(manual_yaw_deg)) {
    result.error = "core invalid input: manual yaw must be finite";
    return result;
  }

  PoleOrientationOverride next = authoritative_.override_state.pole_orientation_by_pole[pole_id];
  if (!next.base_yaw_deg.has_value()) {
    next.base_yaw_deg = pole->world_transform.rotation_euler_deg.z;
  }
  if (next.manual_yaw_deg.has_value() && std::abs(*next.manual_yaw_deg - manual_yaw_deg) <= kLengthToleranceM) {
    result.ok = true;
    result.value = pole_id;
    return result;
  }

  const Pole old_pole = *pole;
  next.manual_yaw_deg = NormalizeYawDeg(manual_yaw_deg);
  authoritative_.override_state.pole_orientation_by_pole[pole_id] = next;
  pole->world_transform.rotation_euler_deg.z = *next.manual_yaw_deg;
  finalize_pole_transform_update(pole_id, old_pole, &result.change_set);
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPole, pole_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }

  result.ok = true;
  result.value = pole_id;
  return result;
}

EditResult<ObjectId> CoreState::ClearPoleOrientationOverride(ObjectId pole_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ClearPoleOrientationOverride(pole_id); });
  }
  EditResult<ObjectId> result;
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }

  const auto override_it = authoritative_.override_state.pole_orientation_by_pole.find(pole_id);
  if (override_it == authoritative_.override_state.pole_orientation_by_pole.end()) {
    result.ok = true;
    result.value = pole_id;
    return result;
  }

  const PoleOrientationOverride previous_override = override_it->second;
  authoritative_.override_state.pole_orientation_by_pole.erase(override_it);
  const Pole old_pole = *pole;
  if (previous_override.base_yaw_deg.has_value()) {
    pole->world_transform.rotation_euler_deg.z = *previous_override.base_yaw_deg;
  }
  finalize_pole_transform_update(pole_id, old_pole, &result.change_set);
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPole, pole_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }

  result.ok = true;
  result.value = pole_id;
  return result;
}

EditResult<ObjectId> CoreState::SetSpanEndpointSocketOverride(ObjectId span_id, bool is_start_endpoint, int socket_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetSpanEndpointSocketOverride(span_id, is_start_endpoint, socket_id); });
  }
  EditResult<ObjectId> result;
  Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span not found";
    return result;
  }
  SpanEndpointOverride next{};
  if (const auto existing = authoritative_.override_state.span_endpoint_by_span.find(span_id);
      existing != authoritative_.override_state.span_endpoint_by_span.end()) {
    next = existing->second;
  }
  std::optional<int>& slot = is_start_endpoint ? next.socket_a_id : next.socket_b_id;
  if (slot.has_value() && *slot == socket_id) {
    result.ok = true;
    result.value = span_id;
    return result;
  }
  if (runtime_.backbone_index.span_edge_bundle.contains(span_id)) {
    slot = socket_id;
    CoreState trial = *this;
    trial.authoritative_.override_state.span_endpoint_by_span[span_id] = next;
    ChangeSet regenerated_changes{};
    const auto regenerated = trial.regenerate_backbone_span_override(span_id, &regenerated_changes);
    if (!regenerated.ok) {
      result.error = regenerated.error;
      return result;
    }
    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    result.change_set = std::move(regenerated_changes);
    add_unique_id(result.change_set.updated_ids, span_id);
    result.ok = true;
    result.value = span_id;
    return result;
  }
  slot = socket_id;
  authoritative_.override_state.span_endpoint_by_span[span_id] = next;
  touch_span(span_id, true);
  add_unique_id(result.change_set.updated_ids, span_id);
  result.ok = true;
  result.value = span_id;
  return result;
}

EditResult<ObjectId> CoreState::ClearSpanEndpointSocketOverride(ObjectId span_id, bool is_start_endpoint) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ClearSpanEndpointSocketOverride(span_id, is_start_endpoint); });
  }
  EditResult<ObjectId> result;
  Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span not found";
    return result;
  }
  auto it = authoritative_.override_state.span_endpoint_by_span.find(span_id);
  const bool changed = it != authoritative_.override_state.span_endpoint_by_span.end() &&
                       (is_start_endpoint ? it->second.socket_a_id.has_value()
                                          : it->second.socket_b_id.has_value());
  if (!changed) {
    result.ok = true;
    result.value = span_id;
    return result;
  }
  if (runtime_.backbone_index.span_edge_bundle.contains(span_id)) {
    CoreState trial = *this;
    auto trial_it = trial.authoritative_.override_state.span_endpoint_by_span.find(span_id);
    if (trial_it != trial.authoritative_.override_state.span_endpoint_by_span.end()) {
      std::optional<int>& trial_slot = is_start_endpoint ? trial_it->second.socket_a_id : trial_it->second.socket_b_id;
      trial_slot.reset();
      if (!trial_it->second.socket_a_id.has_value() && !trial_it->second.socket_b_id.has_value()) {
        trial.authoritative_.override_state.span_endpoint_by_span.erase(trial_it);
      }
    }
    ChangeSet regenerated_changes{};
    const auto regenerated = trial.regenerate_backbone_span_override(span_id, &regenerated_changes);
    if (!regenerated.ok) {
      result.error = regenerated.error;
      return result;
    }
    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    result.change_set = std::move(regenerated_changes);
    add_unique_id(result.change_set.updated_ids, span_id);
    result.ok = true;
    result.value = span_id;
    return result;
  }
  std::optional<int>& slot = is_start_endpoint ? it->second.socket_a_id : it->second.socket_b_id;
  slot.reset();
  if (!it->second.socket_a_id.has_value() && !it->second.socket_b_id.has_value()) {
    authoritative_.override_state.span_endpoint_by_span.erase(it);
  }
  touch_span(span_id, true);
  add_unique_id(result.change_set.updated_ids, span_id);
  result.ok = true;
  result.value = span_id;
  return result;
}

EditResult<ObjectId> CoreState::SetSpanBranchDownOffsetOverride(ObjectId span_id, double branch_down_offset_m) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetSpanBranchDownOffsetOverride(span_id, branch_down_offset_m); });
  }
  EditResult<ObjectId> result;
  Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span not found";
    return result;
  }
  if (!std::isfinite(branch_down_offset_m) || branch_down_offset_m < 0.0) {
    result.error = "core invalid input: branch down offset override must be finite and >= 0";
    return result;
  }
  SpanSupportOverride next{};
  if (const auto existing = authoritative_.override_state.span_support_by_span.find(span_id);
      existing != authoritative_.override_state.span_support_by_span.end()) {
    next = existing->second;
  }
  if (next.branch_down_offset_m.has_value() && std::abs(*next.branch_down_offset_m - branch_down_offset_m) <= kLengthToleranceM) {
    result.ok = true;
    result.value = span_id;
    return result;
  }
  if (runtime_.backbone_index.span_edge_bundle.contains(span_id)) {
    next.branch_down_offset_m = branch_down_offset_m;
    CoreState trial = *this;
    trial.authoritative_.override_state.span_support_by_span[span_id] = next;
    ChangeSet regenerated_changes{};
    const auto regenerated = trial.regenerate_backbone_span_override(span_id, &regenerated_changes);
    if (!regenerated.ok) {
      result.error = regenerated.error;
      return result;
    }
    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    result.change_set = std::move(regenerated_changes);
    add_unique_id(result.change_set.updated_ids, span_id);
    result.ok = true;
    result.value = span_id;
    return result;
  }
  next.branch_down_offset_m = branch_down_offset_m;
  authoritative_.override_state.span_support_by_span[span_id] = next;
  touch_span(span_id, true);
  add_unique_id(result.change_set.updated_ids, span_id);
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kSpan, span_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }
  result.ok = true;
  result.value = span_id;
  return result;
}

EditResult<ObjectId> CoreState::ClearSpanBranchDownOffsetOverride(ObjectId span_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ClearSpanBranchDownOffsetOverride(span_id); });
  }
  EditResult<ObjectId> result;
  Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span not found";
    return result;
  }
  if (authoritative_.override_state.span_support_by_span.find(span_id) ==
      authoritative_.override_state.span_support_by_span.end()) {
    result.ok = true;
    result.value = span_id;
    return result;
  }
  if (runtime_.backbone_index.span_edge_bundle.contains(span_id)) {
    CoreState trial = *this;
    trial.authoritative_.override_state.span_support_by_span.erase(span_id);
    ChangeSet regenerated_changes{};
    const auto regenerated = trial.regenerate_backbone_span_override(span_id, &regenerated_changes);
    if (!regenerated.ok) {
      result.error = regenerated.error;
      return result;
    }
    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    result.change_set = std::move(regenerated_changes);
    add_unique_id(result.change_set.updated_ids, span_id);
    result.ok = true;
    result.value = span_id;
    return result;
  }
  authoritative_.override_state.span_support_by_span.erase(span_id);
  touch_span(span_id, true);
  add_unique_id(result.change_set.updated_ids, span_id);
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kSpan, span_id});
  if (!plan.ok) {
    result.error = plan.error;
    return result;
  }
  const auto updated = execute_update_plan(plan.value);
  if (!updated.ok) {
    result.error = updated.error;
    return result;
  }
  result.ok = true;
  result.value = span_id;
  return result;
}

EditResult<ObjectId> CoreState::SetPolePlacementMode(ObjectId pole_id, PlacementMode mode) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.SetPolePlacementMode(pole_id, mode); });
  }
  EditResult<ObjectId> result;
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }
  if (pole->placement_mode == mode) {
    result.ok = true;
    result.value = pole_id;
    return result;
  }
  apply_pole_placement_mode(*pole, mode);
  add_unique_id(result.change_set.updated_ids, pole_id);
  result.ok = true;
  result.value = pole_id;
  return result;
}

void CoreState::finalize_pole_transform_update(ObjectId pole_id, const Pole& old_pole, ChangeSet* change_set) {
  if (change_set != nullptr) {
    add_unique_id(change_set->updated_ids, pole_id);
  }
  refresh_owned_endpoints_from_pole(pole_id, change_set, &old_pole);
  if (const SavedBackboneNode* node = view().backbone_node_for_pole(pole_id); node != nullptr) {
    const Vec3d by = view().poles().find(pole_id)->world_transform.position - node->position;
    if (Length(by) > kStrictLengthToleranceM) shift_backbone_node(node->node_id, by);
  }
}

EditResult<bool> CoreState::refresh_backbone_rows_for_incident_edges(
    ObjectId pole_id, ChangeSet* change_set) {
  EditResult<bool> out{};
  out.ok = true;
  out.value = false;
  const SavedBackboneNode* moved_node = view().backbone_node_for_pole(pole_id);
  if (moved_node == nullptr) {
    return out;
  }

  std::unordered_set<ObjectId> changed_edges{};
  std::unordered_set<ObjectId> affected_nodes{};
  // Everything here is read before it is edited; a writable reference would
  // copy the page it reads.
  const BackboneIndex& graph = view().backbone_index();
  if (const auto edges = graph.node_edges.find(moved_node->node_id); edges != graph.node_edges.end()) {
    for (ObjectId edge_id : edges->second) {
      const SavedBackboneEdge* edge = view().backbone_edge(edge_id);
      const auto live = graph.edge_bundles.find(edge_id);
      if (edge == nullptr || live == graph.edge_bundles.end() || live->second.empty()) continue;
      changed_edges.insert(edge_id);
      affected_nodes.insert(edge->node_a);
      affected_nodes.insert(edge->node_b);
    }
  }
  if (changed_edges.empty()) {
    return out;
  }

  struct PlannedEndpoint {
    std::size_t binding_index = 0;
    generation::backbone::EndpointRowRepresentation representation{};
    Vec3d logical_local{};
    ObjectId bundle_id = kInvalidObjectId;
  };
  std::vector<PlannedEndpoint> planned{};
  std::vector<std::size_t> binding_indices{};
  for (ObjectId node_id : affected_nodes) {
    const auto held = graph.port_bindings_by_node.find(node_id);
    if (held == graph.port_bindings_by_node.end()) continue;
    binding_indices.insert(binding_indices.end(), held->second.begin(), held->second.end());
  }
  std::ranges::sort(binding_indices);
  for (const std::size_t index : binding_indices) {
    const SavedBackbonePortBinding& binding =
        std::as_const(authoritative_.backbone.port_bindings)[index];
    const SavedBackboneEdgeBundle* edge_bundle =
        view().backbone_edge_bundle(binding.edge_bundle_id);
    if (edge_bundle == nullptr) {
      out.ok = false;
      out.error = "backbone internal: backbone reposition: edge bundle is missing";
      return out;
    }
    const EditResult<generation::backbone::EndpointRowRepresentation>
        representation =
            generation::backbone::DeriveEndpointRowRepresentation(*this,
                                                                  binding);
    if (!representation.ok) {
      out.ok = false;
      out.error = representation.error;
      return out;
    }
    const bool directly_changed =
        changed_edges.find(edge_bundle->edge_id) != changed_edges.end();
    bool peer_changed = false;
    if (representation.value.peer_edge_bundle_id != kInvalidObjectId) {
      const SavedBackboneEdgeBundle* peer =
          view().backbone_edge_bundle(
              representation.value.peer_edge_bundle_id);
      peer_changed =
          peer != nullptr &&
          changed_edges.find(peer->edge_id) != changed_edges.end();
    }
    if (!directly_changed && !peer_changed) {
      continue;
    }
    Port* port = authoritative_.edit_state.ports.find(binding.port_id);
    const Pole* owner =
        port == nullptr
            ? nullptr
            : authoritative_.edit_state.poles.find(port->owner_pole_id);
    if (port == nullptr || owner == nullptr) {
      out.ok = false;
      out.error = "backbone internal: backbone reposition: endpoint port is missing";
      return out;
    }
    if (port->position_mode == PortPositionMode::kManual ||
        port->user_edited_position) {
      out.ok = false;
      out.error =
          "backbone reposition unsupported: derived row would move a manual port";
      return out;
    }
    planned.push_back(
        {index, representation.value,
         WorldPointToLocal(BuildPoleFrame(owner->world_transform,
                                          binding.layout_yaw_deg),
                           port->world_position),
         edge_bundle->bundle_id});
  }

  const auto group_key = [](const PlannedEndpoint& endpoint) {
    return std::make_tuple(
        endpoint.representation.row_key.node_id,
        endpoint.representation.row_key.edge_a,
        endpoint.representation.row_key.edge_b, endpoint.bundle_id,
        endpoint.representation.layout_yaw_deg);
  };
  std::sort(planned.begin(), planned.end(),
            [&](const PlannedEndpoint& lhs, const PlannedEndpoint& rhs) {
              const SavedBackbonePortBinding& lhs_binding =
                  authoritative_.backbone.port_bindings[lhs.binding_index];
              const SavedBackbonePortBinding& rhs_binding =
                  authoritative_.backbone.port_bindings[rhs.binding_index];
              return std::tuple_cat(
                         group_key(lhs),
                         std::make_tuple(lhs_binding.lane_index,
                                         lhs_binding.row_key.edge_id,
                                         lhs_binding.port_id)) <
                     std::tuple_cat(
                         group_key(rhs),
                         std::make_tuple(rhs_binding.lane_index,
                                         rhs_binding.row_key.edge_id,
                                         rhs_binding.port_id));
            });

  for (std::size_t begin = 0; begin < planned.size();) {
    std::size_t end = begin + 1;
    const SavedBackbonePortBinding& first_binding =
        authoritative_.backbone.port_bindings[planned[begin].binding_index];
    while (end < planned.size() &&
           group_key(planned[end]) == group_key(planned[begin]) &&
           authoritative_.backbone.port_bindings[planned[end].binding_index]
                   .lane_index == first_binding.lane_index) {
      ++end;
    }
    const Port* first_port =
        authoritative_.edit_state.ports.find(first_binding.port_id);
    const Pole* owner =
        first_port == nullptr
            ? nullptr
            : authoritative_.edit_state.poles.find(first_port->owner_pole_id);
    if (owner == nullptr) {
      out.ok = false;
      out.error = "backbone internal: backbone reposition: row owner is missing";
      return out;
    }
    const Vec3d position = LocalPointToWorld(
        BuildPoleFrame(owner->world_transform,
                       planned[begin].representation.layout_yaw_deg),
        planned[begin].logical_local);
    for (std::size_t index = begin; index < end; ++index) {
      SavedBackbonePortBinding& binding =
          authoritative_.backbone.port_bindings[planned[index].binding_index];
      Port* port = authoritative_.edit_state.ports.find(binding.port_id);
      if (port == nullptr) {
        out.ok = false;
        out.error = "backbone internal: backbone reposition: planned port is missing";
        return out;
      }
      const bool yaw_changed =
          std::abs(NormalizeYawDeg(binding.layout_yaw_deg -
                                   planned[index]
                                       .representation.layout_yaw_deg)) >
          kLengthToleranceM;
      const bool moved = Length(port->world_position - position) > kStrictLengthToleranceM;
      binding.layout_yaw_deg =
          planned[index].representation.layout_yaw_deg;
      if (moved) {
        port->world_position = position;
      }
      if (moved || yaw_changed) {
        out.value = true;
        if (change_set != nullptr) {
          add_unique_id(change_set->updated_ids, port->id);
          touch_connected_spans_from_port(port->id, change_set);
        }
      }
    }
    begin = end;
  }
  return out;
}

void CoreState::refresh_owned_endpoints_from_pole(ObjectId pole_id, ChangeSet* change_set, const Pole* previous_pole,
                                                  const PortLayoutYawOverride* previous_row_layout_yaw_override) {
  state_internal::EndpointRefreshService::RefreshOwnedEndpointsFromPole(*this, pole_id, change_set, previous_pole,
                                                                        previous_row_layout_yaw_override);
}

EditResult<ObjectId> CoreState::DeletePole(ObjectId pole_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.DeletePole(pole_id); });
  }
  EditResult<ObjectId> result;
  const Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }

  std::vector<ObjectId> owned_ports{};
  if (const auto it = runtime_.relation_index.ports_by_pole.find(pole_id); it != runtime_.relation_index.ports_by_pole.end()) {
    owned_ports = it->second;
  }
  std::vector<ObjectId> owned_anchors{};
  if (const auto it = runtime_.relation_index.anchors_by_pole.find(pole_id); it != runtime_.relation_index.anchors_by_pole.end()) {
    owned_anchors = it->second;
  }

  for (ObjectId port_id : owned_ports) {
    const auto spans_it = runtime_.connection_index.spans_by_port.find(port_id);
    if (spans_it != runtime_.connection_index.spans_by_port.end() && !spans_it->second.empty()) {
      result.error = "core unsupported: pole still has connected spans";
      return result;
    }
  }
  for (ObjectId anchor_id : owned_anchors) {
    const auto spans_it = runtime_.connection_index.spans_by_anchor.find(anchor_id);
    if (spans_it != runtime_.connection_index.spans_by_anchor.end() && !spans_it->second.empty()) {
      result.error = "core unsupported: pole still has connected anchors";
      return result;
    }
  }

  for (ObjectId port_id : owned_ports) {
    runtime_.connection_index.spans_by_port.erase(port_id);
    if (authoritative_.edit_state.ports.remove(port_id)) {
      add_unique_id(result.change_set.deleted_ids, port_id);
    }
  }
  runtime_.relation_index.ports_by_pole.erase(pole_id);

  for (ObjectId anchor_id : owned_anchors) {
    runtime_.connection_index.spans_by_anchor.erase(anchor_id);
    if (authoritative_.edit_state.anchors.remove(anchor_id)) {
      add_unique_id(result.change_set.deleted_ids, anchor_id);
    }
  }
  runtime_.relation_index.anchors_by_pole.erase(pole_id);

  authoritative_.override_state.pole_orientation_by_pole.erase(pole_id);
  if (authoritative_.edit_state.poles.remove(pole_id)) {
    add_unique_id(result.change_set.deleted_ids, pole_id);
  }

  // The pole is gone, so deriving its share again leaves it holding nothing.
  EditResult<bool> refreshed = refresh_model_instances_for_poles({pole_id});
  if (!refreshed.ok) {
    result.error = refreshed.error;
    return result;
  }

  result.ok = true;
  result.value = pole_id;
  return result;
}

EditResult<ObjectId> CoreState::DeleteSpan(ObjectId span_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.DeleteSpan(span_id); });
  }
  EditResult<ObjectId> result;
  const Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span not found";
    return result;
  }

  const Span copy = *span;
  // The rows at both ends lose this Span, so their fittings are derived again
  // once it is gone; the poles are read while the ports still name them.
  std::vector<ObjectId> affected_poles{};
  for (ObjectId port_id : {copy.port_a_id, copy.port_b_id}) {
    const Port* port = authoritative_.edit_state.ports.find(port_id);
    if (port != nullptr) add_unique_id(affected_poles, port->owner_pole_id);
  }
  touch_topology_related_spans_for_ports({copy.port_a_id, copy.port_b_id}, copy.id, &result.change_set);
  remove_span_from_indexes(copy);
  authoritative_.edit_state.spans.remove(span_id);
  runtime_.span_runtime_states.remove(span_id);
  remove_span_from_caches(span_id);

  std::vector<ObjectId> remove_attachments{};
  if (const auto it = runtime_.relation_index.attachments_by_span.find(span_id); it != runtime_.relation_index.attachments_by_span.end()) {
    remove_attachments = it->second;
  }
  for (ObjectId attachment_id : remove_attachments) {
    authoritative_.edit_state.attachments.remove(attachment_id);
    add_unique_id(result.change_set.deleted_ids, attachment_id);
  }
  runtime_.relation_index.attachments_by_span.erase(span_id);

  EditResult<bool> refreshed = refresh_model_instances_for_poles(affected_poles);
  if (!refreshed.ok) {
    result.error = refreshed.error;
    return result;
  }

  result.ok = true;
  result.value = span_id;
  result.change_set.deleted_ids.push_back(span_id);
  return result;
}

EditResult<ObjectId> CoreState::ApplyPoleType(ObjectId pole_id, PoleTypeId pole_type_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ApplyPoleType(pole_id, pole_type_id); });
  }
  EditResult<ObjectId> result;
  Pole* pole = authoritative_.edit_state.poles.find(pole_id);
  if (pole == nullptr) {
    result.error = "core invalid input: pole not found";
    return result;
  }
  const PoleTypeDefinition* pole_type = find_pole_type(pole_type_id);
  if (pole_type == nullptr) {
    result.error = "core invalid input: pole type not found";
    return result;
  }
  if (const auto ports_it = runtime_.relation_index.ports_by_pole.find(pole_id);
      ports_it != runtime_.relation_index.ports_by_pole.end()) {
    for (ObjectId port_id : ports_it->second) {
      const Port* port = authoritative_.edit_state.ports.find(port_id);
      if (port == nullptr || state_internal::FindPortPlacementBandForPort(*this, *pole_type, *port) != nullptr) {
        continue;
      }
      if (view().backbone_port_binding_for_port(port_id) != nullptr) {
        result.error = "backbone unsupported: saved placement band is missing from target pole type";
        return result;
      }
    }
  }

  pole->pole_type_id = pole_type_id;
  result.change_set.updated_ids.push_back(pole_id);
  const double planted = PlantedPoleHeightM(view().variation_settings(), pole->world_transform.position,
                                            pole_type->default_height_m);
  if (std::abs(pole->height_m - planted) > kStrictLengthToleranceM) {
    pole->height_m = planted;
    add_unique_id(result.change_set.updated_ids, pole_id);
  }

  auto recompute_band_local = [&](const PortPlacementBand& band, double* out_scale, bool* out_angle_correction) {
    Vec3d adjusted_local{0.0, band.lateral_center_m, band.height_center_m};
    const bool apply_angle_correction = authoritative_.layout_settings.angle_correction_enabled &&
                                        pole->context.kind == PoleContextKind::kCorner &&
                                        band.side != SlotSide::kCenter;
    double applied_scale = 1.0;
    if (apply_angle_correction) {
      adjusted_local.y =
          state_internal::apply_corner_side_scale(
              adjusted_local.y, band.side, pole->context.corner_turn_sign, pole->context.side_scale);
      if (std::abs(band.lateral_center_m) > kLengthToleranceM) {
        applied_scale = std::abs(adjusted_local.y / band.lateral_center_m);
      }
    }
    adjusted_local.y = std::clamp(adjusted_local.y, band.lateral_min_m, band.lateral_max_m);
    adjusted_local.z = std::clamp(adjusted_local.z, band.height_min_m, band.height_max_m);
    adjusted_local = apply_pole_clearance_to_local(*pole, adjusted_local, band.side);
    if (out_scale != nullptr) {
      *out_scale = applied_scale;
    }
    if (out_angle_correction != nullptr) {
      *out_angle_correction = apply_angle_correction;
    }
    return adjusted_local;
  };

  const auto owned_port_ids_it = runtime_.relation_index.ports_by_pole.find(pole_id);
  if (owned_port_ids_it != runtime_.relation_index.ports_by_pole.end()) {
    for (ObjectId port_id : owned_port_ids_it->second) {
      Port* existing_port = authoritative_.edit_state.ports.find(port_id);
      if (existing_port == nullptr || !existing_port->generated_from_template ||
          existing_port->position_mode != PortPositionMode::kAuto) {
        continue;
      }

      const PortPlacementBand* band_ptr =
          state_internal::FindPortPlacementBandForPort(*this, *pole_type, *existing_port);
      if (band_ptr == nullptr) {
        continue;
      }

      double applied_scale = 1.0;
      bool apply_angle_correction = false;
      const PortPlacementBand dressed_band = WithDressing(
          *band_ptr, state_internal::DressingOnPole(*this, *pole, *band_ptr));
      const Vec3d adjusted_local = recompute_band_local(dressed_band, &applied_scale, &apply_angle_correction);
      const Vec3d world_position =
          local_to_world_on_pole(pole->world_transform,
                                 effective_port_layout_yaw_deg(*pole, existing_port->id, existing_port->category),
                                 adjusted_local);
      if (LengthSquared(existing_port->world_position - world_position) > kStrictLengthToleranceM ||
          existing_port->angle_correction_applied != apply_angle_correction ||
          std::abs(existing_port->side_scale_applied - applied_scale) > kStrictLengthToleranceM) {
        existing_port->world_position = world_position;
        existing_port->angle_correction_applied = apply_angle_correction;
        existing_port->side_scale_applied = apply_angle_correction ? applied_scale : 1.0;
        apply_port_position_mode(*existing_port, PortPositionMode::kAuto, PortPlacementSourceKind::kPlacementBand);
        add_unique_id(result.change_set.updated_ids, existing_port->id);
        touch_connected_spans_from_port(existing_port->id, &result.change_set);
      }
    }
  }

  const double anchor_yaw = effective_pole_yaw_deg(*pole);
  std::vector<const Anchor*> anchors_on_pole;
  const auto anchor_ids_it = runtime_.relation_index.anchors_by_pole.find(pole_id);
  if (anchor_ids_it != runtime_.relation_index.anchors_by_pole.end()) {
    for (ObjectId anchor_id : anchor_ids_it->second) {
      const Anchor* anchor = authoritative_.edit_state.anchors.find(anchor_id);
      if (anchor != nullptr) {
        anchors_on_pole.push_back(anchor);
      }
    }
  }

  for (const PortPlacementBand& band : pole_type->port_bands) {
    if (!band.enabled || is_port_band_used(pole_id, band)) {
      continue;
    }
    double applied_scale = 1.0;
    bool apply_angle_correction = false;
    const Vec3d adjusted_local = recompute_band_local(
        WithDressing(band, DressingForBand(authoritative_.variation_settings, *pole, *pole_type, band)),
        &applied_scale, &apply_angle_correction);
    const Vec3d world_position =
        local_to_world_on_pole(pole->world_transform,
                               effective_port_layout_yaw_deg(*pole, kInvalidObjectId, band.category),
                               adjusted_local);
    EditResult<ObjectId> add_port_result = AddPort(pole_id, world_position, category_to_port_kind(band.category),
                                                   category_to_port_layer(band.category), band.local_direction);
    if (!add_port_result.ok) {
      result.error = add_port_result.error;
      return result;
    }
    Port* created = authoritative_.edit_state.ports.find(add_port_result.value);
    if (created != nullptr) {
      created->category = band.category;
      created->template_layer = band.layer;
      created->template_side = band.side;
      created->template_role = band.role;
      created->generated_from_template = true;
      created->generated_by_rule = true;
      created->angle_correction_applied = apply_angle_correction;
      created->side_scale_applied = apply_angle_correction ? applied_scale : 1.0;
      apply_port_position_mode(*created, PortPositionMode::kAuto, PortPlacementSourceKind::kPlacementBand);
      add_unique_id(result.change_set.updated_ids, created->id);
    }
    append_change_set(result.change_set, add_port_result.change_set);
  }

  auto has_matching_anchor_hint = [&](const AnchorSlotTemplate& hint) -> bool {
    const PoleFrame frame = BuildPoleFrame(pole->world_transform, anchor_yaw);
    for (const Anchor* anchor : anchors_on_pole) {
      if (anchor == nullptr || anchor->support_kind != hint.usage) {
        continue;
      }
      const Vec3d local = WorldPointToLocal(frame, anchor->world_position);
      const Vec3d diff = local - hint.local_position;
      const double dist2 = Dot(diff, diff);
      if (dist2 <= kGeometryToleranceM) {
        return true;
      }
    }
    return false;
  };

  for (const AnchorSlotTemplate& slot : pole_type->anchor_slots) {
    if (!slot.enabled) {
      continue;
    }
    if (has_matching_anchor_hint(slot)) {
      continue;
    }

    const Vec3d world_position =
        local_to_world_on_pole(pole->world_transform, effective_pole_yaw_deg(*pole), slot.local_position);
    EditResult<ObjectId> add_anchor_result = AddAnchor(pole_id, world_position, slot.usage, 1.0);
    if (!add_anchor_result.ok) {
      result.error = add_anchor_result.error;
      return result;
    }
    Anchor* created = authoritative_.edit_state.anchors.find(add_anchor_result.value);
    if (created != nullptr) {
      created->generated_from_template = true;
      add_unique_id(result.change_set.updated_ids, created->id);
      anchors_on_pole.push_back(created);
    }
    append_change_set(result.change_set, add_anchor_result.change_set);
  }

  result.ok = true;
  result.value = pole_id;
  return result;
}

EditResult<bool> CoreState::UpdateGeometrySettings(const GeometrySettings& settings, bool mark_all_spans_dirty) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateGeometrySettings(settings, mark_all_spans_dirty); });
  }
  EditResult<bool> result;
  GeometrySettings normalized = settings;
  normalized.curve_samples = std::max(2, normalized.curve_samples);
  if (normalized.sag_factor < 0.0) {
    normalized.sag_factor = 0.0;
  }
  normalized.pole_clearance_m = std::max(0.0, normalized.pole_clearance_m);

  const bool changed = normalized.curve_samples != authoritative_.geometry_settings.curve_samples ||
                       normalized.sag_enabled != authoritative_.geometry_settings.sag_enabled ||
                       std::abs(normalized.sag_factor - authoritative_.geometry_settings.sag_factor) > kStrictLengthToleranceM ||
                       std::abs(normalized.pole_clearance_m - authoritative_.geometry_settings.pole_clearance_m) > kStrictLengthToleranceM;

  EditResult<UpdatePlan> plan{};
  if (changed) {
    bool has_source_projection_endpoint = false;
    for (const SavedBackboneSpanBinding& binding : std::as_const(authoritative_.backbone.span_bindings)) {
      const SpanLayoutRulesView rules = span_layout_rules(binding.span_id);
      if (!rules.has_rule()) {
        continue;
      }
      if (rules.rule->start.source_projection.valid() || rules.rule->end.source_projection.valid()) {
        has_source_projection_endpoint = true;
        break;
      }
    }
    plan = make_update_plan({has_source_projection_endpoint ? UpdateKind::kReposition : UpdateKind::kReshape,
                             UpdateTargetKind::kAllSpans, kInvalidObjectId});
    if (!plan.ok) {
      result.error = plan.error;
      return result;
    }
  }
  authoritative_.geometry_settings = normalized;
  result.ok = true;
  result.value = changed;

  if (changed) {
    const auto updated = execute_update_plan(plan.value);
    if (!updated.ok) {
      result.error = updated.error;
      result.ok = false;
      return result;
    }
    result.change_set.updated_ids = plan.value.affected.spans;
  }
  return result;
}

EditResult<bool> CoreState::UpdateLayoutSettings(const LayoutSettings& settings) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateLayoutSettings(settings); });
  }
  EditResult<bool> result;
  LayoutSettings normalized = settings;
  normalized.corner_threshold_deg = std::clamp(normalized.corner_threshold_deg, 0.0, 179.0);
  normalized.min_side_scale = std::clamp(normalized.min_side_scale, 0.5, kMaxCornerSideScale);
  normalized.max_side_scale =
      std::clamp(normalized.max_side_scale, normalized.min_side_scale, kMaxCornerSideScale);

  const bool changed = normalized.angle_correction_enabled != authoritative_.layout_settings.angle_correction_enabled ||
                       std::abs(normalized.corner_threshold_deg - authoritative_.layout_settings.corner_threshold_deg) > kLengthToleranceM ||
                       std::abs(normalized.min_side_scale - authoritative_.layout_settings.min_side_scale) > kLengthToleranceM ||
                       std::abs(normalized.max_side_scale - authoritative_.layout_settings.max_side_scale) > kLengthToleranceM;

  if (!changed) {
    result.ok = true;
    result.value = false;
    return result;
  }

  if (!authoritative_.backbone.span_bindings.empty()) {
    struct LayoutRegenerateScope {
      int conductor_count = 0;
      BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
      ObjectId bundle_id = kInvalidObjectId;
      std::vector<ObjectId> edge_bundle_ids{};
    };

    const SavedBackboneGraph& graph = view().backbone();
    auto vector_has_id = [](const std::vector<ObjectId>& ids, ObjectId id) {
      return std::find(ids.begin(), ids.end(), id) != ids.end();
    };
    auto edge_bundle_by_id = [&](ObjectId edge_bundle_id) -> const SavedBackboneEdgeBundle* {
      for (const SavedBackboneEdgeBundle& edge_bundle : graph.edge_bundles) {
        if (edge_bundle.edge_bundle_id == edge_bundle_id) {
          return &edge_bundle;
        }
      }
      return nullptr;
    };
    std::unordered_map<ObjectId, std::vector<ObjectId>> continuity_neighbors{};
    auto add_neighbor = [&](ObjectId a, ObjectId b) {
      if (a == kInvalidObjectId || b == kInvalidObjectId || a == b) return;
      std::vector<ObjectId>& values = continuity_neighbors[a];
      if (!vector_has_id(values, b)) {
        values.push_back(b);
      }
    };
    for (const SavedBackboneRowContinuity& continuity : graph.row_continuities) {
      add_neighbor(continuity.a.edge_bundle_id, continuity.b.edge_bundle_id);
      add_neighbor(continuity.b.edge_bundle_id, continuity.a.edge_bundle_id);
    }

    std::vector<LayoutRegenerateScope> scopes{};
    std::vector<ObjectId> covered_edge_bundle_ids{};
    for (const SavedBackboneEdgeBundle& seed_edge_bundle : graph.edge_bundles) {
      if (vector_has_id(covered_edge_bundle_ids, seed_edge_bundle.edge_bundle_id)) {
        continue;
      }
      const Bundle* seed_bundle = view().bundles().find(seed_edge_bundle.bundle_id);
      if (seed_bundle == nullptr) {
        result.error = "backbone unsupported: backbone regenerate: layout settings scope is incomplete";
        return result;
      }
      LayoutRegenerateScope scope{};
      scope.conductor_count = seed_bundle->conductor_count;
      scope.bundle_template_id = seed_bundle->bundle_template_id;
      scope.bundle_id = seed_edge_bundle.bundle_id;
      std::vector<ObjectId> pending{seed_edge_bundle.edge_bundle_id};
      for (std::size_t i = 0; i < pending.size(); ++i) {
        const ObjectId current_id = pending[i];
        const SavedBackboneEdgeBundle* current = edge_bundle_by_id(current_id);
        const Bundle* current_bundle = current == nullptr ? nullptr : view().bundles().find(current->bundle_id);
        if (current == nullptr || current_bundle == nullptr ||
            current->bundle_id != scope.bundle_id ||
            current_bundle->bundle_template_id != scope.bundle_template_id) {
          continue;
        }
        if (!vector_has_id(scope.edge_bundle_ids, current_id)) {
          scope.edge_bundle_ids.push_back(current_id);
        }
        if (!vector_has_id(covered_edge_bundle_ids, current_id)) {
          covered_edge_bundle_ids.push_back(current_id);
        }
        const auto neighbors_it = continuity_neighbors.find(current_id);
        if (neighbors_it == continuity_neighbors.end()) {
          continue;
        }
        for (ObjectId neighbor_id : neighbors_it->second) {
          if (!vector_has_id(pending, neighbor_id)) {
            pending.push_back(neighbor_id);
          }
        }
      }
      if (scope.edge_bundle_ids.empty()) {
        result.error = "backbone unsupported: backbone regenerate: layout settings scope has no edge bundles";
        return result;
      }
      scopes.push_back(std::move(scope));
    }

    CoreState trial = *this;
    trial.authoritative_.layout_settings = normalized;
    ChangeSet regenerated_changes{};
    for (const LayoutRegenerateScope& scope : scopes) {
      const auto bundle_template_it = trial.authoritative_.bundle_templates.find(scope.bundle_template_id);
      if (bundle_template_it == trial.authoritative_.bundle_templates.end()) {
        result.error = "core invalid input: bundle template not found";
        return result;
      }
      const BundleTemplate previous = bundle_template_it->second;
      // A layout edit preserves the resolved count of each concrete Bundle.
      const BackboneLaneCountTransition lanes{scope.conductor_count, scope.conductor_count};
      const auto regenerated = trial.regenerate_backbone_edge_bundles(
          scope.bundle_template_id, previous, previous, &regenerated_changes, nullptr,
          &scope.edge_bundle_ids, nullptr, BackboneRegenerateCause::kLayoutSettings, &lanes);
      if (!regenerated.ok) {
        result.error = regenerated.error;
        return result;
      }
    }
    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    result.change_set = std::move(regenerated_changes);
    result.ok = true;
    result.value = true;
    return result;
  }

  authoritative_.layout_settings = normalized;
  result.ok = true;
  result.value = true;
  return result;
}

EditResult<bool> CoreState::UpdateVisualSettings(const VisualSettings& settings, bool mark_all_spans_dirty) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateVisualSettings(settings, mark_all_spans_dirty); });
  }
  EditResult<bool> result;
  VisualSettings normalized = settings;
  normalized.insulator_radius_m = std::max(0.0, normalized.insulator_radius_m);
  normalized.insulator_length_m = std::max(0.0, normalized.insulator_length_m);

  const bool changed = normalized.enable_insulators != authoritative_.visual_settings.enable_insulators ||
                       std::abs(normalized.insulator_radius_m - authoritative_.visual_settings.insulator_radius_m) > kStrictLengthToleranceM ||
                       std::abs(normalized.insulator_length_m - authoritative_.visual_settings.insulator_length_m) > kStrictLengthToleranceM;

  EditResult<UpdatePlan> plan{};
  if (changed) {
    plan = make_update_plan({UpdateKind::kRedraw, UpdateTargetKind::kAllSpans,
                             kInvalidObjectId});
    if (!plan.ok) {
      result.error = plan.error;
      return result;
    }
  }
  authoritative_.visual_settings = normalized;
  result.ok = true;
  result.value = changed;
  if (changed) {
    const auto updated = execute_update_plan(plan.value);
    if (!updated.ok) {
      result.error = updated.error;
      result.ok = false;
      return result;
    }
    result.change_set.updated_ids = plan.value.affected.spans;
  }
  return result;
}

EditResult<bool> CoreState::UpdateVariationSettings(const VariationSettings& settings, bool mark_all_spans_dirty) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateVariationSettings(settings, mark_all_spans_dirty); });
  }
  EditResult<bool> result;
  VariationSettings normalized = settings;
  normalized.global_seed = (normalized.global_seed == 0) ? 1 : normalized.global_seed;
  normalized.world_cell_size_m = std::max(1.0, normalized.world_cell_size_m);
  normalized.world_bias_scale = std::max(0.0, normalized.world_bias_scale);
  normalized.flow_bias_scale = std::max(0.0, normalized.flow_bias_scale);
  normalized.pole_delta_scale = std::max(0.0, normalized.pole_delta_scale);
  normalized.local_jitter_scale = std::max(0.0, normalized.local_jitter_scale);
  normalized.sag_variation_scale = std::max(0.0, normalized.sag_variation_scale);
  normalized.branch_down_offset_variation_scale = std::max(0.0, normalized.branch_down_offset_variation_scale);
  normalized.cable_gauge_variation_scale = std::max(0.0, normalized.cable_gauge_variation_scale);
  normalized.section_spread_variation_scale = std::max(0.0, normalized.section_spread_variation_scale);
  normalized.section_twist_variation_scale = std::max(0.0, normalized.section_twist_variation_scale);
  normalized.connection_slack_variation_scale = std::max(0.0, normalized.connection_slack_variation_scale);

  const VariationSettings& current = authoritative_.variation_settings;
  const bool changed =
      normalized.enabled != current.enabled || normalized.global_seed != current.global_seed ||
      std::abs(normalized.world_cell_size_m - current.world_cell_size_m) > kStrictLengthToleranceM ||
      std::abs(normalized.world_bias_scale - current.world_bias_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.flow_bias_scale - current.flow_bias_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.pole_delta_scale - current.pole_delta_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.local_jitter_scale - current.local_jitter_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.sag_variation_scale - current.sag_variation_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.branch_down_offset_variation_scale - current.branch_down_offset_variation_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.cable_gauge_variation_scale - current.cable_gauge_variation_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.section_spread_variation_scale - current.section_spread_variation_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.section_twist_variation_scale - current.section_twist_variation_scale) > kStrictLengthToleranceM ||
      std::abs(normalized.connection_slack_variation_scale - current.connection_slack_variation_scale) > kStrictLengthToleranceM;

  EditResult<UpdatePlan> plan{};
  if (changed) {
    plan = make_update_plan({UpdateKind::kReshape, UpdateTargetKind::kAllSpans,
                             kInvalidObjectId});
    if (!plan.ok) {
      result.error = plan.error;
      return result;
    }
  }
  authoritative_.variation_settings = normalized;
  result.ok = true;
  result.value = changed;
  if (changed) {
    const auto updated = execute_update_plan(plan.value);
    if (!updated.ok) {
      result.error = updated.error;
      result.ok = false;
      return result;
    }
    result.change_set.updated_ids = plan.value.affected.spans;
  }
  return result;
}

EditResult<bool> CoreState::UpdateContextProfile(const ContextProfile& profile, bool mark_all_spans_dirty) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateContextProfile(profile, mark_all_spans_dirty); });
  }
  EditResult<bool> result;
  ContextProfile normalized = profile;
  normalized.age = std::clamp(normalized.age, 0.0, 1.0);
  normalized.clutter = std::clamp(normalized.clutter, 0.0, 1.0);
  normalized.regularity = std::clamp(normalized.regularity, 0.0, 1.0);
  normalized.service_mix = std::clamp(normalized.service_mix, 0.0, 1.0);
  normalized.style_seed = (normalized.style_seed == 0) ? 1 : normalized.style_seed;

  const ContextProfile& current = authoritative_.context_profile;
  const bool changed = std::abs(normalized.age - current.age) > kStrictLengthToleranceM ||
                       std::abs(normalized.clutter - current.clutter) > kStrictLengthToleranceM ||
                       std::abs(normalized.regularity - current.regularity) > kStrictLengthToleranceM ||
                       std::abs(normalized.service_mix - current.service_mix) > kStrictLengthToleranceM ||
                       normalized.style_seed != current.style_seed;

  if (changed && !authoritative_.backbone.span_bindings.empty()) {
    result.error = "backbone unsupported: context profile is not consumed by generated outputs";
    return result;
  }
  authoritative_.context_profile = normalized;
  result.ok = true;
  result.value = changed;
  return result;
}

EditResult<bool> CoreState::UpdateCableTemplate(const CableTemplate& cable_template) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateCableTemplate(cable_template); });
  }
  static const std::vector<ObjectId> kNoPreferredVisibleSpans{};
  return UpdateCableTemplate(cable_template, kNoPreferredVisibleSpans);
}

EditResult<bool> CoreState::UpdateCableTemplate(const CableTemplate& cable_template,
                                                const std::vector<ObjectId>& preferred_visible_span_ids) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateCableTemplate(cable_template, preferred_visible_span_ids); });
  }
  return state_internal::TemplateMutationService::UpdateCableTemplate(*this, cable_template, preferred_visible_span_ids);
}

EditResult<bool> CoreState::UpdatePoleTypeDefinition(const PoleTypeDefinition& pole_type) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdatePoleTypeDefinition(pole_type); });
  }
  return update_pole_type_and_refresh_instances(pole_type);
}

EditResult<bool> CoreState::UpdateBundleTemplate(const BundleTemplate& bundle_template) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateBundleTemplate(bundle_template); });
  }
  return state_internal::TemplateMutationService::UpdateBundleTemplate(*this, bundle_template);
}

EditResult<bool> CoreState::UpdateBackboneBundleConductorCount(ObjectId bundle_id, int conductor_count) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateBackboneBundleConductorCount(bundle_id, conductor_count); });
  }
  if (backbone_bundle_variation_for_bundle(bundle_id) != nullptr) {
    EditResult<bool> result{};
    result.error =
        "backbone unsupported: recipe-backed Bundle instance must be changed by explicit variation Apply";
    result.classify_error();
    return result;
  }
  return state_internal::TemplateMutationService::UpdateBackboneBundleConductorCount(
      *this, bundle_id, conductor_count);
}

EditResult<bool> CoreState::UpdateBackboneBundlePlacement(ObjectId bundle_id, bool placement_explicit,
                                                          double height_m, double lateral_m, double spacing_m) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateBackboneBundlePlacement(bundle_id, placement_explicit, height_m, lateral_m, spacing_m); });
  }
  EditResult<bool> result;
  const Bundle* bundle = authoritative_.edit_state.bundles.find(bundle_id);
  if (bundle == nullptr) {
    result.error = "core invalid input: bundle not found";
    return result;
  }
  if (backbone_bundle_variation_for_bundle(bundle_id) != nullptr) {
    result.error =
        "backbone unsupported: recipe-backed Bundle instance must be changed by explicit variation Apply";
    result.classify_error();
    return result;
  }
  if (!std::isfinite(height_m) || !std::isfinite(lateral_m) || !std::isfinite(spacing_m) || spacing_m <= 0.0) {
    result.error = "core invalid input: bundle placement is invalid";
    return result;
  }
  if (bundle->placement_explicit == placement_explicit &&
      bundle->height_m == height_m &&
      bundle->lateral_m == lateral_m &&
      bundle->phase_spacing_m == spacing_m &&
      bundle->spacing_override_m == spacing_m) {
    result.ok = true;
    result.value = false;
    return result;
  }

  std::vector<ObjectId> edge_bundle_ids{};
  const BackboneIndex& graph = view().backbone_index();
  if (const auto edges = graph.bundle_edge.find(bundle_id); edges != graph.bundle_edge.end()) {
    for (ObjectId edge_id : edges->second) {
      const auto row = graph.edge_bundle_by_edge_and_bundle.find({edge_id, bundle_id});
      if (row != graph.edge_bundle_by_edge_and_bundle.end()) add_unique_id(edge_bundle_ids, row->second);
    }
  }
  if (edge_bundle_ids.empty()) {
    result.error = "core invalid input: bundle placement update requires a generated backbone bundle";
    return result;
  }

  CoreState trial = *this;
  ChangeSet change_set{};
  Bundle* trial_bundle = trial.authoritative_.edit_state.bundles.find(bundle_id);
  if (trial_bundle == nullptr) {
    result.error = "core invalid input: bundle not found";
    return result;
  }
  trial_bundle->placement_explicit = placement_explicit;
  trial_bundle->height_m = height_m;
  trial_bundle->lateral_m = lateral_m;
  trial_bundle->phase_spacing_m = spacing_m;
  trial_bundle->spacing_override_m = spacing_m;
  add_unique_id(change_set.updated_ids, bundle_id);

  struct PlannedPortPosition {
    ObjectId port_id = kInvalidObjectId;
    Vec3d position{};
  };
  std::vector<PlannedPortPosition> planned_port_positions{};
  std::unordered_set<ObjectId> planned_port_ids{};
  std::vector<ObjectId> changed_port_ids{};
  for (ObjectId edge_bundle_id : edge_bundle_ids) {
    const SavedBackboneEdgeBundle* edge_bundle = trial.view().backbone_edge_bundle(edge_bundle_id);
    const SavedBackboneEdge* edge =
        edge_bundle == nullptr ? nullptr : trial.view().backbone_edge(edge_bundle->edge_id);
    if (edge_bundle == nullptr || edge == nullptr) {
      result.error = "backbone internal: bundle placement update: saved edge bundle is missing";
      return result;
    }
    const auto port_bindings = trial.view().backbone_port_bindings_for_edge_bundle(edge_bundle_id);
    if (port_bindings.empty()) {
      result.error = "backbone internal: bundle placement update: saved port bindings are missing";
      return result;
    }
    const bool uses_lane_bands = !placement_explicit && std::adjacent_find(
        port_bindings.begin(), port_bindings.end(), [](const auto* a, const auto* b) {
          return a != nullptr && b != nullptr && a->placement_band_id != b->placement_band_id;
        }) != port_bindings.end();
    for (const SavedBackbonePortBinding* binding : port_bindings) {
      if (binding == nullptr) continue;
      if (planned_port_ids.find(binding->port_id) != planned_port_ids.end()) {
        continue;
      }
      Port* port = trial.authoritative_.edit_state.ports.find(binding->port_id);
      const auto* node = trial.view().backbone_node(binding->row_key.node_id);
      if (port && port->owner_pole_id == kInvalidObjectId && node &&
          node->support_kind == SupportKind::kMidair && node->has_source_edge) {
        continue; // This endpoint follows its saved carrier projection.
      }
      const Pole* pole = port == nullptr ? nullptr : trial.authoritative_.edit_state.poles.find(port->owner_pole_id);
      const PoleTypeDefinition* pole_type = pole == nullptr ? nullptr : trial.find_pole_type(pole->pole_type_id);
      const PortPlacementBand* band =
          pole_type == nullptr ? nullptr : state_internal::FindPortPlacementBandById(*pole_type, binding->placement_band_id);
      if (port == nullptr || pole == nullptr || band == nullptr) {
        result.error = "backbone internal: bundle placement update: saved port placement is missing";
        return result;
      }
      PortPlacementBand placement_band = *band;
      if (placement_explicit) {
        placement_band.height_center_m = height_m;
        placement_band.lateral_center_m =
            SeatedLateralM(trial.view().variation_settings(), pole->world_transform.position, band->category, lateral_m);
      }
      const double lane_offset = uses_lane_bands
                                     ? 0.0
                                     : generation::backbone::LaneOffset(
                                           binding->lane_index, trial_bundle->conductor_count, spacing_m);
      const Vec3d next_position = generation::backbone::PortWorldPositionForLayoutYaw(
          *pole, binding->layout_yaw_deg,
          WithDressing(placement_band, state_internal::DressingOnPole(trial, *pole, placement_band)),
          lane_offset, edge->lateral_offset_m, 0.0);
      if ((port->position_mode == PortPositionMode::kManual || port->user_edited_position) &&
          Length(port->world_position - next_position) > kStrictLengthToleranceM) {
        result.error = "backbone unsupported: bundle placement update unsupported: manual port would move";
        return result;
      }
      planned_port_ids.insert(port->id);
      planned_port_positions.push_back({port->id, next_position});
    }
  }

  for (const PlannedPortPosition& planned : planned_port_positions) {
    Port* port = trial.authoritative_.edit_state.ports.find(planned.port_id);
    if (port == nullptr) {
      result.error = "backbone internal: bundle placement update: planned port is missing";
      return result;
    }
    if (Length(port->world_position - planned.position) > kStrictLengthToleranceM) {
      port->world_position = planned.position;
      add_unique_id(changed_port_ids, port->id);
      add_unique_id(change_set.updated_ids, port->id);
    }
  }

  UpdatePlan combined_plan{};
  combined_plan.kind = UpdateKind::kReposition;
  for (ObjectId port_id : changed_port_ids) {
    trial.touch_connected_spans_from_port(port_id, &change_set);
    const auto plan = trial.make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPort, port_id});
    if (!plan.ok) {
      result.error = plan.error;
      return result;
    }
    append_plan(&combined_plan, plan.value);
  }
  if (!changed_port_ids.empty()) {
    const auto updated = trial.execute_update_plan(combined_plan);
    if (!updated.ok) {
      result.error = updated.error;
      return result;
    }
  }

  const ValidationResult validation = trial.Validate();
  for (const ValidationIssue& issue : validation.issues) {
    if (issue.severity == ValidationSeverity::kError) {
      result.error = "backbone invalid input: bundle placement update validation failed: " + issue.code + ": " + issue.message;
      return result;
    }
  }

  publish_trial_state(trial);
  result.change_set = std::move(change_set);
  result.ok = true;
  result.value = true;
  return result;
}

EditResult<bool> CoreState::RegisterModelAssemblyTemplate(
    const ModelAssemblyTemplate& model_assembly_template) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.RegisterModelAssemblyTemplate(model_assembly_template); });
  }
  EditResult<bool> result{};
  if (model_assembly_template.id == kInvalidModelAssemblyTemplateId) {
    result.error = "model assembly invalid input: model assembly registration requires a valid id";
    return result;
  }
  if (authoritative_.model_assembly_templates.contains(model_assembly_template.id)) {
    result.error = "model assembly invalid input: model assembly template already exists";
    return result;
  }

  CoreState trial = *this;
  trial.authoritative_.model_assembly_templates.emplace(model_assembly_template.id,
                                                        model_assembly_template);
  const ValidationResult validation = trial.Validate();
  for (const ValidationIssue& issue : validation.issues) {
    if (issue.severity != ValidationSeverity::kError) {
      continue;
    }
    result.error = "model assembly invalid input: model assembly registration: " + issue.code + ": " + issue.message;
    return result;
  }

  authoritative_.model_assembly_templates.emplace(model_assembly_template.id,
                                                   model_assembly_template);
  result.ok = true;
  result.value = true;
  return result;
}

EditResult<bool> CoreState::UpdateModelAssemblyTemplate(
    const ModelAssemblyTemplate& model_assembly_template) {
  return UpdateModelAssemblyTemplates({model_assembly_template});
}

EditResult<bool> CoreState::UpdateModelAssemblyTemplates(
    const std::vector<ModelAssemblyTemplate>& model_assembly_templates) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateModelAssemblyTemplates(model_assembly_templates); });
  }
  EditResult<bool> result{};
  CoreState trial = *this;
  std::unordered_set<ModelAssemblyTemplateId> updated_templates{};
  for (const ModelAssemblyTemplate& model_assembly_template : model_assembly_templates) {
    const auto existing = trial.authoritative_.model_assembly_templates.find(model_assembly_template.id);
    if (existing == trial.authoritative_.model_assembly_templates.end()) {
      result.error = "model assembly invalid input: model assembly template not found";
      return result;
    }
    existing->second = model_assembly_template;
    updated_templates.insert(model_assembly_template.id);
  }
  const ValidationResult validation = trial.Validate();
  for (const ValidationIssue& issue : validation.issues) {
    if (issue.severity == ValidationSeverity::kError) {
      result.error = "model assembly invalid input: model assembly update: " + issue.code + ": " + issue.message;
      return result;
    }
  }

  // Model updates may move the endpoint itself. Resolve the saved placement
  // rules first, then use the same update path as other geometry edits.
  UpdatePlan plan{};
  plan.kind = UpdateKind::kReshape;
  for (const Bundle& bundle : trial.authoritative_.edit_state.bundles.items()) {
    const auto* tpl = trial.find_bundle_template(bundle.bundle_template_id);
    if (!tpl) continue;
    const auto updated = [&](ModelAssemblyTemplateId id) { return updated_templates.contains(id); };
    const bool fixture = updated(tpl->row_fixture_assembly_id) || updated(tpl->endpoint_fixture_assembly_id);
    if (!fixture && !updated(tpl->inline_assembly_id) && !updated(tpl->support_branch_assembly_id) &&
        !updated(tpl->tap_assembly_id) && !updated(tpl->outlet_binding_assembly_id)) continue;
    const auto& index = trial.runtime_.relation_index.spans_by_bundle;
    const auto spans = index.find(bundle.id);
    if (spans == index.end()) continue;
    if (fixture) plan.kind = UpdateKind::kReposition;
    for (ObjectId span_id : spans->second) add_unique_id(plan.affected.spans, span_id);
  }
  // With no direct spans the decoration catalog still needs a visual refresh.
  auto scoped = trial.complete_update_plan(std::move(plan));
  if (!scoped.ok) {
    result.error = scoped.error;
    return result;
  }
  const auto updated = trial.execute_update_plan(scoped.value);
  if (!updated.ok) return updated;
  publish_trial_state(trial);
  result.ok = true;
  result.value = true;
  result.change_set.updated_ids = std::move(scoped.value.affected.spans);
  return result;
}

EditResult<bool> CoreState::ApplyBundleRelatedPoleTypeToExistingPoles(BundleTemplateId bundle_template_id) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ApplyBundleRelatedPoleTypeToExistingPoles(bundle_template_id); });
  }
  EditResult<bool> result;
  const BundleTemplate* bundle_template = find_bundle_template(bundle_template_id);
  if (bundle_template == nullptr) {
    result.error = "core invalid input: bundle template not found";
    return result;
  }
  if (bundle_template->related_pole_type_id == kInvalidPoleTypeId) {
    result.ok = true;
    result.value = false;
    return result;
  }
  if (find_pole_type(bundle_template->related_pole_type_id) == nullptr) {
    result.error = "core invalid input: related pole type not found";
    return result;
  }

  std::unordered_set<ObjectId> target_pole_ids;
  for (const Bundle& bundle : authoritative_.edit_state.bundles.items()) {
    if (bundle.bundle_template_id != bundle_template_id) {
      continue;
    }
    const auto spans_it = runtime_.relation_index.spans_by_bundle.find(bundle.id);
    if (spans_it == runtime_.relation_index.spans_by_bundle.end()) {
      continue;
    }
    for (ObjectId span_id : spans_it->second) {
      const Span* span = authoritative_.edit_state.spans.find(span_id);
      if (span == nullptr) {
        continue;
      }
      const Port* port_a = authoritative_.edit_state.ports.find(span->port_a_id);
      const Port* port_b = authoritative_.edit_state.ports.find(span->port_b_id);
      if (port_a != nullptr && port_a->owner_pole_id != kInvalidObjectId) {
        target_pole_ids.insert(port_a->owner_pole_id);
      }
      if (port_b != nullptr && port_b->owner_pole_id != kInvalidObjectId) {
        target_pole_ids.insert(port_b->owner_pole_id);
      }
    }
  }
  std::vector<ObjectId> ordered_target_pole_ids(target_pole_ids.begin(), target_pole_ids.end());
  std::sort(ordered_target_pole_ids.begin(), ordered_target_pole_ids.end());

  std::vector<ObjectId> active_backbone_pole_ids{};
  for (ObjectId pole_id : ordered_target_pole_ids) {
    if (runtime_.backbone_index.pole_node.contains(pole_id)) {
      active_backbone_pole_ids.push_back(pole_id);
    }
  }

  if (!active_backbone_pole_ids.empty()) {
    struct RelatedPoleRegenerateScope {
      BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
      ObjectId bundle_id = kInvalidObjectId;
      std::vector<ObjectId> edge_bundle_ids{};
    };

    std::vector<RelatedPoleRegenerateScope> scopes{};
    const SavedBackboneGraph& graph = view().backbone();
    auto vector_has_id = [](const std::vector<ObjectId>& ids, ObjectId id) {
      return std::find(ids.begin(), ids.end(), id) != ids.end();
    };
    auto edge_bundle_by_id = [&](ObjectId edge_bundle_id) -> const SavedBackboneEdgeBundle* {
      for (const SavedBackboneEdgeBundle& edge_bundle : graph.edge_bundles) {
        if (edge_bundle.edge_bundle_id == edge_bundle_id) {
          return &edge_bundle;
        }
      }
      return nullptr;
    };
    std::unordered_map<ObjectId, std::vector<ObjectId>> continuity_neighbors{};
    auto add_neighbor = [&](ObjectId a, ObjectId b) {
      if (a == kInvalidObjectId || b == kInvalidObjectId || a == b) return;
      std::vector<ObjectId>& values = continuity_neighbors[a];
      if (!vector_has_id(values, b)) {
        values.push_back(b);
      }
    };
    for (const SavedBackboneRowContinuity& continuity : graph.row_continuities) {
      add_neighbor(continuity.a.edge_bundle_id, continuity.b.edge_bundle_id);
      add_neighbor(continuity.b.edge_bundle_id, continuity.a.edge_bundle_id);
    }
    std::vector<ObjectId> covered_edge_bundle_ids{};
    auto component_for = [&](ObjectId seed_edge_bundle_id, BundleTemplateId scoped_template_id, ObjectId bundle_id) {
      std::vector<ObjectId> component{};
      std::vector<ObjectId> pending{seed_edge_bundle_id};
      for (std::size_t i = 0; i < pending.size(); ++i) {
        const ObjectId current_id = pending[i];
        if (vector_has_id(component, current_id)) {
          continue;
        }
        const SavedBackboneEdgeBundle* current = edge_bundle_by_id(current_id);
        const Bundle* bundle = current == nullptr ? nullptr : view().bundles().find(current->bundle_id);
        if (current == nullptr || bundle == nullptr || current->bundle_id != bundle_id ||
            bundle->bundle_template_id != scoped_template_id) {
          continue;
        }
        component.push_back(current_id);
        const auto neighbors_it = continuity_neighbors.find(current_id);
        if (neighbors_it == continuity_neighbors.end()) {
          continue;
        }
        for (ObjectId neighbor_id : neighbors_it->second) {
          if (!vector_has_id(pending, neighbor_id)) {
            pending.push_back(neighbor_id);
          }
        }
      }
      return component;
    };

    for (ObjectId pole_id : active_backbone_pole_ids) {
      const BackboneFrontier frontier = view().pole_frontier(pole_id);
      for (ObjectId edge_bundle_id : frontier.edge_bundle_ids) {
        if (vector_has_id(covered_edge_bundle_ids, edge_bundle_id)) {
          continue;
        }
        const SavedBackboneEdgeBundle* edge_bundle = view().backbone_edge_bundle(edge_bundle_id);
        const Bundle* bundle = edge_bundle == nullptr ? nullptr : view().bundles().find(edge_bundle->bundle_id);
        if (edge_bundle == nullptr || bundle == nullptr) {
          result.error = "backbone unsupported: backbone regenerate: related pole type scope is incomplete";
          return result;
        }
        RelatedPoleRegenerateScope scope{};
        scope.bundle_template_id = bundle->bundle_template_id;
        scope.bundle_id = edge_bundle->bundle_id;
        scope.edge_bundle_ids = component_for(edge_bundle_id, scope.bundle_template_id, scope.bundle_id);
        if (scope.edge_bundle_ids.empty()) {
          result.error = "backbone unsupported: backbone regenerate: related pole type scope has no edge bundles";
          return result;
        }
        for (ObjectId scoped_edge_bundle_id : scope.edge_bundle_ids) {
          add_unique_id(covered_edge_bundle_ids, scoped_edge_bundle_id);
        }
        scopes.push_back(std::move(scope));
      }
    }

    const PoleTypeDefinition* related_type = find_pole_type(bundle_template->related_pole_type_id);
    if (related_type == nullptr) {
      result.error = "core invalid input: related pole type not found";
      return result;
    }

    CoreState trial = *this;
    ChangeSet trial_changes{};
    for (ObjectId pole_id : ordered_target_pole_ids) {
      if (std::find(active_backbone_pole_ids.begin(), active_backbone_pole_ids.end(), pole_id) !=
          active_backbone_pole_ids.end()) {
        Pole* pole = trial.authoritative_.edit_state.poles.find(pole_id);
        if (pole == nullptr) {
          result.error = "core invalid input: pole not found";
          return result;
        }
        pole->pole_type_id = bundle_template->related_pole_type_id;
        const double planted = PlantedPoleHeightM(
            trial.view().variation_settings(), pole->world_transform.position,
            related_type->default_height_m);
        if (std::abs(pole->height_m - planted) > kStrictLengthToleranceM) {
          pole->height_m = planted;
        }
        add_unique_id(trial_changes.updated_ids, pole_id);
        continue;
      }
      const auto apply = trial.ApplyPoleType(pole_id, bundle_template->related_pole_type_id);
      if (!apply.ok) {
        result.error = apply.error;
        return result;
      }
      append_change_set(trial_changes, apply.change_set);
    }

    ChangeSet regenerated_changes{};
    for (const RelatedPoleRegenerateScope& scope : scopes) {
      const auto bundle_template_it = trial.authoritative_.bundle_templates.find(scope.bundle_template_id);
      if (bundle_template_it == trial.authoritative_.bundle_templates.end()) {
        result.error = "core invalid input: bundle template not found";
        return result;
      }
      const BundleTemplate previous = bundle_template_it->second;
      auto regenerated = trial.regenerate_backbone_edge_bundles(scope.bundle_template_id, previous, previous,
                                                                &regenerated_changes, nullptr,
                                                                &scope.edge_bundle_ids, related_type);
      if (!regenerated.ok) {
        result.error = regenerated.error;
        return result;
      }
    }

    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    append_change_set(result.change_set, trial_changes);
    append_change_set(result.change_set, regenerated_changes);
    result.ok = true;
    result.value = true;
    return result;
  }

  result.ok = true;
  result.value = false;
  for (ObjectId pole_id : ordered_target_pole_ids) {
    const auto apply = ApplyPoleType(pole_id, bundle_template->related_pole_type_id);
    if (!apply.ok) {
      result.ok = false;
      result.error = apply.error;
      return result;
    }
    append_change_set(result.change_set, apply.change_set);
    result.value = true;
  }
  return result;
}

EditResult<bool> CoreState::UpdateAttachmentTemplate(const AttachmentTemplate& attachment_template,
                                                     bool mark_dependent_spans_dirty) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.UpdateAttachmentTemplate(attachment_template, mark_dependent_spans_dirty); });
  }
  return state_internal::TemplateMutationService::UpdateAttachmentTemplate(*this, attachment_template,
                                                                          mark_dependent_spans_dirty);
}

EditResult<bool> CoreState::ResetAllSpanReferenceLengths(bool mark_all_spans_dirty) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ResetAllSpanReferenceLengths(mark_all_spans_dirty); });
  }
  return state_internal::TemplateMutationService::ResetAllSpanReferenceLengths(*this, mark_all_spans_dirty);
}

EditResult<bool> CoreState::ensure_default_endpoint_attachments_for_span(ObjectId span_id) {
  EditResult<bool> result;
  const Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    result.error = "core invalid input: span not found";
    return result;
  }
  const Bundle* bundle = authoritative_.edit_state.bundles.find(span->bundle_id);
  if (bundle == nullptr) {
    result.ok = true;
    result.value = false;
    return result;
  }
  const BundleTemplate* bundle_template = find_bundle_template(bundle->bundle_template_id);
  if (bundle_template == nullptr) {
    result.error = "core invalid input: bundle template not found";
    return result;
  }
  const CableTemplate* cable_template = find_cable_template(bundle_template->cable_template_id);
  if (cable_template == nullptr) {
    result.error = "core invalid input: cable template not found";
    return result;
  }
  const AttachmentTemplateId desired_template_id = cable_template->default_endpoint_attachment_template_id;
  const AttachmentTemplate* attachment_template = desired_template_id == kInvalidAttachmentTemplateId
                                                     ? nullptr
                                                     : find_attachment_template(desired_template_id);
  if (desired_template_id != kInvalidAttachmentTemplateId && attachment_template == nullptr) {
    result.error = "core invalid input: default endpoint attachment template not found";
    return result;
  }

  auto ensure_endpoint_attachment = [&](bool is_start_endpoint, double t) -> bool {
    Span* span_edit = authoritative_.edit_state.spans.find(span_id);
    if (span_edit == nullptr) {
      result.error = "core invalid input: span not found";
      return false;
    }
    ObjectId& attachment_slot = is_start_endpoint ? span_edit->endpoint_attachment_a_id : span_edit->endpoint_attachment_b_id;
    if (attachment_slot != kInvalidObjectId) {
      const Attachment* existing = authoritative_.edit_state.attachments.find(attachment_slot);
      if (existing == nullptr) {
        result.error = "core invalid input: endpoint attachment not found";
        return false;
      }
      if (existing->origin == AttachmentOrigin::kUser || existing->template_id == desired_template_id) {
        return true;
      }
      const ObjectId old_attachment_id = existing->id;
      authoritative_.edit_state.attachments.remove(old_attachment_id);
      index_remove(runtime_.relation_index.attachments_by_span, span_id, old_attachment_id);
      attachment_slot = kInvalidObjectId;
      touch_span(span_id, true);
      add_unique_id(result.change_set.deleted_ids, old_attachment_id);
      add_unique_id(result.change_set.updated_ids, span_id);
      result.value = true;
    }
    if (desired_template_id == kInvalidAttachmentTemplateId) {
      return true;
    }
    const auto add_attachment =
        AddAttachment(span_id, t, attachment_template->kind, 0.0, desired_template_id);
    if (!add_attachment.ok) {
      result.error = add_attachment.error;
      return false;
    }
    Attachment* added = authoritative_.edit_state.attachments.find(add_attachment.value);
    Span* updated_span = authoritative_.edit_state.spans.find(span_id);
    if (added == nullptr || updated_span == nullptr) {
      result.error = "core invalid input: default endpoint attachment creation failed";
      return false;
    }
    added->origin = AttachmentOrigin::kDefaultEndpoint;
    ObjectId& updated_slot = is_start_endpoint ? updated_span->endpoint_attachment_a_id : updated_span->endpoint_attachment_b_id;
    updated_slot = add_attachment.value;
    append_change_set(result.change_set, add_attachment.change_set);
    add_unique_id(result.change_set.updated_ids, span_id);
    result.value = true;
    return true;
  };

  result.ok = ensure_endpoint_attachment(true, 0.0) && ensure_endpoint_attachment(false, 1.0);
  return result;
}

EditResult<bool> CoreState::update_pole_type_and_refresh_instances(const PoleTypeDefinition& pole_type) {
  EditResult<bool> result;
  auto it = authoritative_.pole_types.find(pole_type.id);
  if (it == authoritative_.pole_types.end()) {
    result.error = "core invalid input: pole type not found";
    return result;
  }
  if (pole_type.pole_visual_assembly_id != kInvalidModelAssemblyTemplateId) {
    const auto assembly_it = authoritative_.model_assembly_templates.find(
        pole_type.pole_visual_assembly_id);
    if (assembly_it == authoritative_.model_assembly_templates.end()) {
      result.error = "model assembly invalid input: pole type references unknown model assembly";
      return result;
    }
    if (assembly_it->second.wire_socket.has_value()) {
      result.error = "model assembly invalid input: pole visual assembly must not own a wire socket";
      return result;
    }
  }
  if (pole_type_definition_equals(it->second, pole_type)) {
    result.ok = true;
    result.value = false;
    return result;
  }

  const PoleTypeDefinition before = it->second;
  std::vector<ObjectId> pole_ids{};
  std::vector<ObjectId> active_backbone_pole_ids{};
  pole_ids.reserve(authoritative_.edit_state.poles.size());
  for (const Pole& pole : authoritative_.edit_state.poles.items()) {
    if (pole.pole_type_id != pole_type.id) {
      continue;
    }
    pole_ids.push_back(pole.id);
    if (runtime_.backbone_index.pole_node.contains(pole.id)) {
      active_backbone_pole_ids.push_back(pole.id);
    }
  }

  if (!active_backbone_pole_ids.empty() && !pole_type_placement_only_change(before, pole_type)) {
    struct PoleTypeRegenerateScope {
      BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
      ObjectId bundle_id = kInvalidObjectId;
      std::vector<ObjectId> edge_bundle_ids{};
    };

    std::vector<PoleTypeRegenerateScope> scopes{};
    const SavedBackboneGraph& graph = view().backbone();
    auto vector_has_id = [](const std::vector<ObjectId>& ids, ObjectId id) {
      return std::find(ids.begin(), ids.end(), id) != ids.end();
    };
    auto edge_bundle_by_id = [&](ObjectId edge_bundle_id) -> const SavedBackboneEdgeBundle* {
      for (const SavedBackboneEdgeBundle& edge_bundle : graph.edge_bundles) {
        if (edge_bundle.edge_bundle_id == edge_bundle_id) {
          return &edge_bundle;
        }
      }
      return nullptr;
    };
    std::unordered_map<ObjectId, std::vector<ObjectId>> continuity_neighbors{};
    auto add_neighbor = [&](ObjectId a, ObjectId b) {
      if (a == kInvalidObjectId || b == kInvalidObjectId || a == b) return;
      std::vector<ObjectId>& values = continuity_neighbors[a];
      if (!vector_has_id(values, b)) {
        values.push_back(b);
      }
    };
    for (const SavedBackboneRowContinuity& continuity : graph.row_continuities) {
      add_neighbor(continuity.a.edge_bundle_id, continuity.b.edge_bundle_id);
      add_neighbor(continuity.b.edge_bundle_id, continuity.a.edge_bundle_id);
    }
    std::vector<ObjectId> covered_edge_bundle_ids{};
    auto component_for = [&](ObjectId seed_edge_bundle_id, BundleTemplateId bundle_template_id, ObjectId bundle_id) {
      std::vector<ObjectId> component{};
      std::vector<ObjectId> pending{seed_edge_bundle_id};
      for (std::size_t i = 0; i < pending.size(); ++i) {
        const ObjectId current_id = pending[i];
        if (vector_has_id(component, current_id)) {
          continue;
        }
        const SavedBackboneEdgeBundle* current = edge_bundle_by_id(current_id);
        const Bundle* bundle = current == nullptr ? nullptr : view().bundles().find(current->bundle_id);
        if (current == nullptr || bundle == nullptr || current->bundle_id != bundle_id ||
            bundle->bundle_template_id != bundle_template_id) {
          continue;
        }
        component.push_back(current_id);
        const auto neighbors_it = continuity_neighbors.find(current_id);
        if (neighbors_it == continuity_neighbors.end()) {
          continue;
        }
        for (ObjectId neighbor_id : neighbors_it->second) {
          if (!vector_has_id(pending, neighbor_id)) {
            pending.push_back(neighbor_id);
          }
        }
      }
      return component;
    };

    for (ObjectId pole_id : active_backbone_pole_ids) {
      const BackboneFrontier frontier = view().pole_frontier(pole_id);
      for (ObjectId edge_bundle_id : frontier.edge_bundle_ids) {
        if (vector_has_id(covered_edge_bundle_ids, edge_bundle_id)) {
          continue;
        }
        const SavedBackboneEdgeBundle* edge_bundle = view().backbone_edge_bundle(edge_bundle_id);
        const Bundle* bundle = edge_bundle == nullptr ? nullptr : view().bundles().find(edge_bundle->bundle_id);
        if (edge_bundle == nullptr || bundle == nullptr) {
          result.error = "backbone unsupported: backbone regenerate: pole type scope is incomplete";
          return result;
        }
        PoleTypeRegenerateScope scope{};
        scope.bundle_template_id = bundle->bundle_template_id;
        scope.bundle_id = edge_bundle->bundle_id;
        scope.edge_bundle_ids = component_for(edge_bundle_id, scope.bundle_template_id, scope.bundle_id);
        if (scope.edge_bundle_ids.empty()) {
          result.error = "backbone unsupported: backbone regenerate: pole type scope has no edge bundles";
          return result;
        }
        for (ObjectId scoped_edge_bundle_id : scope.edge_bundle_ids) {
          add_unique_id(covered_edge_bundle_ids, scoped_edge_bundle_id);
        }
        scopes.push_back(std::move(scope));
      }
    }

    CoreState trial = *this;
    trial.authoritative_.pole_types[pole_type.id] = pole_type;
    for (ObjectId pole_id : pole_ids) {
      Pole* pole = trial.authoritative_.edit_state.poles.find(pole_id);
      if (pole == nullptr) {
        result.error = "core invalid input: pole not found";
        return result;
      }
      const double planted = PlantedPoleHeightM(
          trial.view().variation_settings(), pole->world_transform.position, pole_type.default_height_m);
      if (std::abs(pole->height_m - planted) > kStrictLengthToleranceM) {
        pole->height_m = planted;
        add_unique_id(result.change_set.updated_ids, pole_id);
      }
      if (std::find(active_backbone_pole_ids.begin(), active_backbone_pole_ids.end(), pole_id) ==
          active_backbone_pole_ids.end()) {
        const auto apply = trial.ApplyPoleType(pole_id, pole_type.id);
        if (!apply.ok) {
          result.error = apply.error;
          return result;
        }
        append_change_set(result.change_set, apply.change_set);
      }
    }

    ChangeSet regenerated_changes{};
    for (const PoleTypeRegenerateScope& scope : scopes) {
      const auto bundle_template_it = trial.authoritative_.bundle_templates.find(scope.bundle_template_id);
      if (bundle_template_it == trial.authoritative_.bundle_templates.end()) {
        result.error = "core invalid input: bundle template not found";
        return result;
      }
      const BundleTemplate previous = bundle_template_it->second;
      auto regenerated = trial.regenerate_backbone_edge_bundles(scope.bundle_template_id, previous, previous,
                                                                &regenerated_changes, nullptr,
                                                                &scope.edge_bundle_ids, &pole_type);
      if (!regenerated.ok) {
        result.error = regenerated.error;
        return result;
      }
    }

    identity_ = trial.identity_;
    authoritative_ = trial.authoritative_;
    runtime_ = trial.runtime_;
    debug_ = trial.debug_;
    append_change_set(result.change_set, regenerated_changes);
    add_unique_id(result.change_set.updated_ids, pole_type.id);
    result.ok = true;
    result.value = true;
    return result;
  }

  UpdatePlan active_plan{};
  active_plan.kind = UpdateKind::kReposition;
  if (!active_backbone_pole_ids.empty()) {
    for (ObjectId pole_id : active_backbone_pole_ids) {
      EditResult<UpdatePlan> plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kPole, pole_id});
      if (!plan.ok) {
        result.error = plan.error;
        return result;
      }
      append_unique(active_plan.affected.poles, plan.value.affected.poles);
      append_unique(active_plan.affected.ports, plan.value.affected.ports);
      append_unique(active_plan.affected.spans, plan.value.affected.spans);
      append_unique(active_plan.affected.edges, plan.value.affected.edges);
    }
    for (ObjectId pole_id : active_backbone_pole_ids) {
      const auto ports_it = runtime_.relation_index.ports_by_pole.find(pole_id);
      if (ports_it == runtime_.relation_index.ports_by_pole.end()) {
        continue;
      }
      for (ObjectId port_id : ports_it->second) {
        const Port* port = authoritative_.edit_state.ports.find(port_id);
        if (port == nullptr || view().backbone_port_binding_for_port(port_id) == nullptr) {
          continue;
        }
        if (state_internal::FindPortPlacementBandForPort(*this, pole_type, *port) == nullptr) {
          result.error = "backbone unsupported: active pole saved placement band no longer exists";
          return result;
        }
      }
    }
  }

  it->second = pole_type;
  result.ok = true;
  result.value = true;

  auto apply_active_backbone_placement = [&](ObjectId pole_id) -> EditResult<bool> {
    EditResult<bool> applied{};
    Pole* pole = authoritative_.edit_state.poles.find(pole_id);
    if (pole == nullptr) {
      applied.error = "core invalid input: pole not found";
      return applied;
    }
    const double planted = PlantedPoleHeightM(view().variation_settings(), pole->world_transform.position,
                                              pole_type.default_height_m);
    if (std::abs(pole->height_m - planted) > kStrictLengthToleranceM) {
      pole->height_m = planted;
      add_unique_id(result.change_set.updated_ids, pole_id);
      applied.value = true;
    }
    const auto owned_port_ids_it = runtime_.relation_index.ports_by_pole.find(pole_id);
    if (owned_port_ids_it != runtime_.relation_index.ports_by_pole.end()) {
      for (ObjectId port_id : owned_port_ids_it->second) {
        Port* existing_port = authoritative_.edit_state.ports.find(port_id);
        const bool backbone_bound_port = runtime_.backbone_index.port_bindings_by_port.contains(port_id);
        if (existing_port == nullptr || (!existing_port->generated_from_template && !backbone_bound_port) ||
            existing_port->position_mode == PortPositionMode::kManual) {
          continue;
        }
        const PortPlacementBand* band_ptr =
            state_internal::FindPortPlacementBandForPort(*this, pole_type, *existing_port);
        if (band_ptr == nullptr) {
          applied.error = "backbone unsupported: active pole port band no longer resolves";
          return applied;
        }
        const PortPlacementBand* previous_band_ptr =
            state_internal::FindPortPlacementBandById(before, band_ptr->band_id);
        if (previous_band_ptr == nullptr) {
          applied.error = "backbone unsupported: active pole previous port band no longer resolves";
          return applied;
        }
        if (port_band_equals(*previous_band_ptr, *band_ptr)) {
          continue;
        }

        const auto worn_height = [&](const PoleTypeDefinition& type, const PortPlacementBand& band) {
          return WithDressing(band, DressingForBand(authoritative_.variation_settings, *pole, type, band)).height_center_m;
        };
        const double layout_yaw =
            effective_port_layout_yaw_deg(*pole, existing_port->id, existing_port->category);
        const Vec3d current_local =
            WorldPointToLocal(BuildPoleFrame(pole->world_transform, layout_yaw),
                              existing_port->world_position);
        Vec3d adjusted_local{
            0.0,
            current_local.y +
                (band_ptr->lateral_center_m - previous_band_ptr->lateral_center_m),
            current_local.z + worn_height(pole_type, *band_ptr) - worn_height(before, *previous_band_ptr),
        };
        const bool apply_angle_correction = authoritative_.layout_settings.angle_correction_enabled &&
                                            pole->context.kind == PoleContextKind::kCorner &&
                                            band_ptr->side != SlotSide::kCenter;
        double applied_scale = 1.0;
        if (apply_angle_correction) {
          adjusted_local.y = state_internal::apply_corner_side_scale(
              adjusted_local.y, band_ptr->side, pole->context.corner_turn_sign, pole->context.side_scale);
          if (std::abs(band_ptr->lateral_center_m) > kLengthToleranceM) {
            applied_scale = std::abs(adjusted_local.y / band_ptr->lateral_center_m);
          }
        }
        adjusted_local = apply_pole_clearance_to_local(*pole, adjusted_local, band_ptr->side);
        const Vec3d world_position =
            local_to_world_on_pole(pole->world_transform,
                                   layout_yaw,
                                   adjusted_local);
        if (LengthSquared(existing_port->world_position - world_position) > kStrictLengthToleranceM ||
            existing_port->angle_correction_applied != apply_angle_correction ||
            std::abs(existing_port->side_scale_applied - applied_scale) > kStrictLengthToleranceM) {
          existing_port->world_position = world_position;
          existing_port->angle_correction_applied = apply_angle_correction;
          existing_port->side_scale_applied = apply_angle_correction ? applied_scale : 1.0;
          apply_port_position_mode(*existing_port, PortPositionMode::kAuto, PortPlacementSourceKind::kPlacementBand);
          add_unique_id(result.change_set.updated_ids, existing_port->id);
          touch_connected_spans_from_port(existing_port->id, &result.change_set);
          applied.value = true;
        }
      }
    }
    applied.ok = true;
    return applied;
  };

  for (ObjectId pole_id : pole_ids) {
    if (std::find(active_backbone_pole_ids.begin(), active_backbone_pole_ids.end(), pole_id) !=
        active_backbone_pole_ids.end()) {
      const auto apply = apply_active_backbone_placement(pole_id);
      if (!apply.ok) {
        result.ok = false;
        result.error = apply.error;
        return result;
      }
      result.value = result.value || apply.value;
      continue;
    }
    const auto apply = ApplyPoleType(pole_id, pole_type.id);
    if (!apply.ok) {
      result.ok = false;
      result.error = apply.error;
      return result;
    }
    append_change_set(result.change_set, apply.change_set);
    add_unique_id(result.change_set.updated_ids, pole_id);
  }
  if (!active_backbone_pole_ids.empty() && !active_plan.affected.spans.empty()) {
    const auto derived = execute_update_plan(active_plan);
    if (!derived.ok) {
      result.ok = false;
      result.error = derived.error;
      return result;
    }
    append_unique(result.change_set.updated_ids, active_plan.affected.spans);
  }
  return result;
}

bool CoreState::has_pole_orientation_override(ObjectId pole_id) const {
  return state_internal::OverrideResolutionService::HasPoleOrientationOverride(*this, pole_id);
}

bool CoreState::has_span_endpoint_socket_override(ObjectId span_id, bool is_start_endpoint) const {
  return state_internal::OverrideResolutionService::HasSpanEndpointSocketOverride(*this, span_id, is_start_endpoint);
}

bool CoreState::has_span_branch_down_offset_override(ObjectId span_id) const {
  return state_internal::OverrideResolutionService::HasSpanBranchDownOffsetOverride(*this, span_id);
}

std::optional<double> CoreState::resolve_pole_manual_yaw_override(const Pole& pole) const {
  return state_internal::OverrideResolutionService::ResolvePoleManualYawOverride(*this, pole);
}

std::optional<bool> CoreState::resolve_pole_flip_180_override(const Pole& pole) const {
  return state_internal::OverrideResolutionService::ResolvePoleFlip180Override(*this, pole);
}

int CoreState::resolve_span_endpoint_socket_id(const Span& span, bool is_start_endpoint) const {
  return state_internal::OverrideResolutionService::ResolveSpanEndpointSocketId(*this, span, is_start_endpoint);
}

double CoreState::resolve_span_branch_down_offset_m(const Span& span, double automatic_value) const {
  return state_internal::OverrideResolutionService::ResolveSpanBranchDownOffsetM(*this, span, automatic_value);
}

double CoreState::effective_pole_yaw_deg(const Pole& pole) const {
  double yaw = pole.world_transform.rotation_euler_deg.z;
  if (const std::optional<double> manual_yaw = resolve_pole_manual_yaw_override(pole); manual_yaw.has_value()) {
    yaw = *manual_yaw;
  }
  if (const std::optional<bool> flip_180 = resolve_pole_flip_180_override(pole); flip_180.value_or(false)) {
    yaw += 180.0;
  }
  return yaw;
}

double CoreState::effective_pole_layout_yaw_deg(const Pole& pole) const {
  return effective_pole_yaw_deg(pole);
}

double CoreState::effective_port_layout_yaw_deg(const Pole& pole, ObjectId port_id,
                                                ConnectionCategory category,
                                                const PortLayoutYawOverride* row_layout_yaw_override) const {
  if (has_pole_orientation_override(pole.id)) {
    return effective_pole_yaw_deg(pole);
  }
  if (row_layout_yaw_override != nullptr && row_layout_yaw_override->category == category) {
    return NormalizeYawDeg(row_layout_yaw_override->yaw_deg);
  }
  if (const SavedBackbonePortBinding* binding = view().backbone_port_binding_for_port(port_id);
      binding != nullptr) {
    return NormalizeYawDeg(binding->layout_yaw_deg);
  }
  return effective_pole_yaw_deg(pole);
}

Vec3d CoreState::to_local_on_pole(const Pole& pole, const Vec3d& world) const {
  return WorldPointToLocal(BuildPoleFrame(pole.world_transform, effective_pole_yaw_deg(pole)), world);
}

SlotSide CoreState::preferred_side_from_geometry(const Pole& pole, const Pole* peer, double eps) const {
  if (peer == nullptr) {
    return SlotSide::kCenter;
  }
  const Vec3d local = to_local_on_pole(pole, peer->world_transform.position);
  if (local.y > eps) {
    return SlotSide::kRight;
  }
  if (local.y < -eps) {
    return SlotSide::kLeft;
  }
  return SlotSide::kCenter;
}

double CoreState::compute_side_scale(PoleContextKind context, double corner_angle_deg) const {
  if (!authoritative_.layout_settings.angle_correction_enabled || context != PoleContextKind::kCorner) {
    return 1.0;
  }
  const double threshold = std::max(0.0, authoritative_.layout_settings.corner_threshold_deg);
  if (corner_angle_deg <= threshold + kLengthToleranceM) {
    return 1.0;
  }
  const double denom = std::max(kGeometryToleranceM, 180.0 - threshold);
  const double normalized = std::clamp((corner_angle_deg - threshold) / denom, 0.0, 1.0);
  const double scale = authoritative_.layout_settings.min_side_scale +
                       (authoritative_.layout_settings.max_side_scale - authoritative_.layout_settings.min_side_scale) * normalized;
  return std::clamp(scale, authoritative_.layout_settings.min_side_scale, authoritative_.layout_settings.max_side_scale);
}

std::string CoreState::next_display_id(std::string_view prefix) {
  std::uint64_t& serial = identity_.display_id_counters[std::string(prefix)];
  ++serial;
  return make_display_id(prefix, serial);
}

void CoreState::add_unique_id(std::vector<ObjectId>& ids, ObjectId id) {
  if (id == kInvalidObjectId) {
    return;
  }
  if (std::find(ids.begin(), ids.end(), id) == ids.end()) {
    ids.push_back(id);
  }
}

void CoreState::index_add(EditMap<ObjectId, std::vector<ObjectId>>& map, ObjectId key, ObjectId value) {
  if (key == kInvalidObjectId || value == kInvalidObjectId) {
    return;
  }
  std::vector<ObjectId>& ids = map[key];
  if (std::find(ids.begin(), ids.end(), value) == ids.end()) {
    ids.push_back(value);
  }
}

void CoreState::index_remove(EditMap<ObjectId, std::vector<ObjectId>>& map, ObjectId key, ObjectId value) {
  if (key == kInvalidObjectId || value == kInvalidObjectId) {
    return;
  }
  auto it = map.find(key);
  if (it == map.end()) {
    return;
  }
  std::vector<ObjectId>& ids = it->second;
  ids.erase(std::remove(ids.begin(), ids.end(), value), ids.end());
  if (ids.empty()) {
    map.erase(it);
  }
}

void CoreState::apply_pole_placement_mode(Pole& pole, PlacementMode mode) {
  pole.placement_mode = mode;
  pole.user_edited = (mode == PlacementMode::kManual);
}

void CoreState::apply_port_position_mode(Port& port, PortPositionMode mode, PortPlacementSourceKind source_hint) {
  port.position_mode = mode;
  if (mode == PortPositionMode::kManual) {
    port.user_edited_position = true;
    port.placement_source = PortPlacementSourceKind::kManualEdit;
    return;
  }

  // Auto mode keeps source semantics explicit and clears manual marker.
  port.user_edited_position = false;
  if (source_hint == PortPlacementSourceKind::kManualEdit) {
    port.placement_source = PortPlacementSourceKind::kGenerated;
  } else {
    port.placement_source = source_hint;
  }
}

double CoreState::pole_radius_at_height_m(const Pole& pole, double local_z_m) const {
  double base_radius = 0.16;
  double top_radius = 0.0;
  const PoleTypeDefinition* pole_type = find_pole_type(pole.pole_type_id);
  if (pole_type != nullptr && pole_type->radius_base_m > 0.0 && pole_type->radius_top_m > 0.0) {
    base_radius = pole_type->radius_base_m;
    top_radius = pole_type->radius_top_m;
  }
  if (top_radius <= 0.0) {
    switch (pole.kind) {
    case PoleKind::kWood:
      base_radius = 0.18;
      break;
    case PoleKind::kConcrete:
      base_radius = 0.22;
      break;
    case PoleKind::kSteel:
      base_radius = 0.14;
      break;
    default:
      base_radius = 0.16;
      break;
    }
  }
  if (top_radius <= 0.0) {
    top_radius = std::max(0.06, base_radius * 0.55);
  }
  const double h = std::max(0.1, pole.height_m);
  const double t = std::clamp(local_z_m / h, 0.0, 1.0);
  return base_radius + (top_radius - base_radius) * t;
}

Vec3d CoreState::apply_pole_clearance_to_local(const Pole& pole, const Vec3d& local, SlotSide side) const {
  Vec3d adjusted = local;
  const double min_offset = pole_radius_at_height_m(pole, std::max(0.0, adjusted.z)) + authoritative_.geometry_settings.pole_clearance_m;
  double sign = (adjusted.y >= 0.0) ? 1.0 : -1.0;
  if (side == SlotSide::kLeft) {
    sign = -1.0;
  } else if (side == SlotSide::kRight) {
    sign = 1.0;
  }
  if (std::abs(adjusted.y) < min_offset) {
    adjusted.y = sign * min_offset;
  }
  return adjusted;
}

bool CoreState::has_zero_length(const Port& a, const Port& b) {
  const double dx = a.world_position.x - b.world_position.x;
  const double dy = a.world_position.y - b.world_position.y;
  const double dz = a.world_position.z - b.world_position.z;
  return (dx * dx + dy * dy + dz * dz) <= (kLengthToleranceM * kLengthToleranceM);
}

std::unordered_map<ObjectId, std::vector<ObjectId>> CoreState::make_expected_port_index(const EditState& edit_state) {
  std::unordered_map<ObjectId, std::vector<ObjectId>> out;
  for (const Span& span : edit_state.spans.items()) {
    out[span.port_a_id].push_back(span.id);
    out[span.port_b_id].push_back(span.id);
  }
  return out;
}

std::unordered_map<ObjectId, std::vector<ObjectId>> CoreState::make_expected_anchor_index(const EditState& edit_state) {
  std::unordered_map<ObjectId, std::vector<ObjectId>> out;
  for (const Span& span : edit_state.spans.items()) {
    if (span.anchor_a_id != kInvalidObjectId) {
      out[span.anchor_a_id].push_back(span.id);
    }
    if (span.anchor_b_id != kInvalidObjectId) {
      out[span.anchor_b_id].push_back(span.id);
    }
  }
  return out;
}

std::unordered_map<ObjectId, std::vector<ObjectId>> CoreState::make_expected_pole_port_index(const EditState& edit_state) {
  std::unordered_map<ObjectId, std::vector<ObjectId>> out;
  for (const Port& port : edit_state.ports.items()) {
    if (port.owner_pole_id != kInvalidObjectId) {
      out[port.owner_pole_id].push_back(port.id);
    }
  }
  return out;
}

std::unordered_map<ObjectId, std::vector<ObjectId>>
CoreState::make_expected_pole_anchor_index(const EditState& edit_state) {
  std::unordered_map<ObjectId, std::vector<ObjectId>> out;
  for (const Anchor& anchor : edit_state.anchors.items()) {
    if (anchor.owner_pole_id != kInvalidObjectId) {
      out[anchor.owner_pole_id].push_back(anchor.id);
    }
  }
  return out;
}

std::unordered_map<ObjectId, std::vector<ObjectId>> CoreState::make_expected_bundle_span_index(const EditState& edit_state) {
  std::unordered_map<ObjectId, std::vector<ObjectId>> out;
  for (const Span& span : edit_state.spans.items()) {
    if (span.bundle_id != kInvalidObjectId) {
      out[span.bundle_id].push_back(span.id);
    }
  }
  return out;
}

std::unordered_map<ObjectId, std::vector<ObjectId>> CoreState::make_expected_span_attachment_index(
    const EditState& edit_state) {
  std::unordered_map<ObjectId, std::vector<ObjectId>> out;
  for (const Attachment& attachment : edit_state.attachments.items()) {
    if (attachment.span_id != kInvalidObjectId) {
      out[attachment.span_id].push_back(attachment.id);
    }
  }
  return out;
}

double CoreState::polyline_length(const std::vector<Vec3d>& polyline) {
  return PolylineLength(polyline);
}

} // namespace city::wire
