#include "detail_curve_input_resolution.hpp"

#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "city/wire/coord_utils.hpp"
#include "../support/hash_mix.hpp"
#include "curve_support.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <tuple>

namespace city::wire {

namespace {

using support::hash_combine;

std::uint64_t fallback_variation_flow_key_for_span(const Span& span) {
  std::uint64_t key = hash_combine(span.generation.generation_session_id, static_cast<std::uint64_t>(span.bundle_id));
  key = hash_combine(key, static_cast<std::uint64_t>(span.endpoint_node_a_id));
  key = hash_combine(key, static_cast<std::uint64_t>(span.endpoint_node_b_id));
  key = hash_combine(key, static_cast<std::uint64_t>(span.placement_context));
  return key;
}

ConnectionCategory category_from_span_layer(SpanLayer layer) {
  switch (layer) {
  case SpanLayer::kHighVoltage:
    return ConnectionCategory::kHighVoltage;
  case SpanLayer::kCommunication:
    return ConnectionCategory::kCommunication;
  case SpanLayer::kOptical:
    return ConnectionCategory::kOptical;
  case SpanLayer::kDrop:
    return ConnectionCategory::kDrop;
  case SpanLayer::kLowVoltage:
  default:
    return ConnectionCategory::kLowVoltage;
  }
}

} // namespace

CurvePassMode curve_pass_mode_from_context(ConnectionContext context) {
  switch (context) {
  case ConnectionContext::kBranchAdd:
    return CurvePassMode::kBranch;
  case ConnectionContext::kDropAdd:
    return CurvePassMode::kTerminate;
  default:
    return CurvePassMode::kPassThrough;
  }
}

std::uint64_t variation_flow_key_for_span(const SpanRuntimeState* runtime, const Span& span) {
  if (runtime != nullptr && runtime->variation_flow_key != 0) {
    return runtime->variation_flow_key;
  }
  return fallback_variation_flow_key_for_span(span);
}

ResolvedStyleContext resolve_style_context_for_span(const CoreState& state, const Span& span, StyleObjectKind object_kind,
                                                    std::uint32_t ordinal, bool is_start_endpoint) {
  const CoreView view = state.view();
  const SpanRuntimeState* runtime = view.find_span_runtime_state(span.id);
  const std::uint64_t variation_flow_key = variation_flow_key_for_span(runtime, span);

  const Bundle* bundle = view.bundles().find(span.bundle_id);
  const BundleTemplate* bundle_template = nullptr;
  if (bundle != nullptr) {
    const auto it = view.bundle_templates().find(bundle->bundle_template_id);
    if (it != view.bundle_templates().end()) {
      bundle_template = &it->second;
    }
  }

  BackboneFlowKind flow_kind = BackboneFlowKind::kMain;
  if (const SpanLayoutEntry* layout = state.span_layout(span.id).entry; layout != nullptr) {
    flow_kind = layout->flow_kind;
  } else {
    const Port* port_a = view.edit_state().ports.find(span.port_a_id);
    const Port* port_b = view.edit_state().ports.find(span.port_b_id);
    if (port_a != nullptr && port_b != nullptr) {
      flow_kind = span_layout_flow_kind_for_span(span, *port_a, *port_b);
    }
  }

  StyleRouteKey route_key{};
  route_key.family_id = variation_flow_key;
  route_key.bundle_template_id = (bundle != nullptr) ? bundle->bundle_template_id : kInvalidBundleTemplateId;
  route_key.category = (bundle_template != nullptr) ? bundle_template->category : category_from_span_layer(span.layer);
  route_key.flow_kind = flow_kind;

  StyleObjectKey object_key{};
  object_key.route = route_key;
  object_key.segment_index = span.generation.generation_order;
  object_key.lane_index = 0;
  object_key.kind = object_kind;
  object_key.ordinal = ordinal;
  object_key.is_start_endpoint = is_start_endpoint;
  return ResolveStyleContext(view.context_profile(), route_key, object_key);
}

CableMaterialStyleKind resolve_effective_cable_material_style(const CableTemplate* cable_template,
                                                              const ResolvedStyleContext& style) {
  const CableMaterialStyleKind template_family =
      (cable_template == nullptr) ? CableMaterialStyleKind::kGeneric : cable_template->material_style;
  if (template_family != CableMaterialStyleKind::kGeneric) {
    return template_family;
  }
  if (style.route.cable_family != CableMaterialStyleKind::kGeneric) {
    return style.route.cable_family;
  }
  if (style.district.cable_family != CableMaterialStyleKind::kGeneric) {
    return style.district.cable_family;
  }
  return CableMaterialStyleKind::kGeneric;
}

CableAttachmentStyleHint resolve_effective_attachment_style(const CableTemplate* cable_template,
                                                            const ResolvedStyleContext& style) {
  const CableAttachmentStyleHint template_family =
      (cable_template == nullptr) ? CableAttachmentStyleHint::kAuto : cable_template->attachment_style;
  if (template_family != CableAttachmentStyleHint::kAuto) {
    return template_family;
  }
  if (style.route.attachment_family != CableAttachmentStyleHint::kAuto) {
    return style.route.attachment_family;
  }
  if (style.district.attachment_family != CableAttachmentStyleHint::kAuto) {
    return style.district.attachment_family;
  }
  return CableAttachmentStyleHint::kDirectThrough;
}

ResolvedSpanCurveInputs resolve_span_curve_inputs(const CoreState& state, const Span& span, const Port& port_a,
                                                  const Port& port_b, const Pole* pole_a, const Pole* pole_b,
                                                  const Vec3d& a, const Vec3d& b, double distance) {
  const CoreView view = state.view();
  const Bundle* bundle = view.bundles().find(span.bundle_id);
  const BundleTemplate* bundle_template = nullptr;
  if (bundle != nullptr) {
    const auto it_bundle_template = view.bundle_templates().find(bundle->bundle_template_id);
    if (it_bundle_template != view.bundle_templates().end()) {
      bundle_template = &it_bundle_template->second;
    }
  }
  const CableTemplate* cable_template = nullptr;
  if (bundle_template != nullptr) {
    const auto it_cable = view.cable_templates().find(bundle_template->cable_template_id);
    if (it_cable != view.cable_templates().end()) {
      cable_template = &it_cable->second;
    }
  }

  const double sag_ratio =
      (cable_template == nullptr) ? view.geometry_settings().sag_factor : cable_template->sag_factor;
  const bool use_reference_length = true;
  const ResolvedStyleContext style = resolve_style_context_for_span(state, span, StyleObjectKind::kSpan, 0, false);

  const SpanLayoutEntry* existing_layout = state.span_layout(span.id).entry;

  ResolvedSpanCurveInputs inputs{};
  inputs.basis_length =
      (use_reference_length && span.reference_length_m > kLengthToleranceM) ? span.reference_length_m : distance;
  if (existing_layout != nullptr) {
    inputs.flow_kind = existing_layout->flow_kind;
  } else {
    inputs.flow_kind = span_layout_flow_kind_for_span(span, port_a, port_b);
  }
  inputs.pass_mode = curve_pass_mode_from_context(span.placement_context);
  inputs.endpoint_mode =
      curve_endpoint_mode_for_attachment_style(resolve_effective_attachment_style(cable_template, style), bundle, bundle_template);
  inputs.continuity_preference =
      (cable_template == nullptr) ? CableContinuityPolicyHint::kAuto : cable_template->continuity_policy;
  inputs.bend_stiffness_hint = (cable_template == nullptr) ? 1.0 : cable_template->bend_stiffness;
  inputs.min_bend_radius_hint_m = (cable_template == nullptr) ? 0.0 : cable_template->min_bend_radius_m;
  const SpanRuntimeState* runtime = view.find_span_runtime_state(span.id);
  inputs.variation_flow_key = variation_flow_key_for_span(runtime, span);
  VariationContext sag_variation_context{};
  // Sag variation belongs to the saved Bundle/lane and route support geometry.
  // Rebuilding a Span must not reroll it through transient Span ids or Port placement.
  sag_variation_context.world_position = {};
  sag_variation_context.pole_id = kInvalidObjectId;
  sag_variation_context.secondary_pole_id = kInvalidObjectId;
  // Conductors on one arm are drawn up together to one tension. Each cable below
  // was pulled on its own, but to the same standard, so none hangs far from the rest.
  const bool one_tension = bundle_template != nullptr &&
      bundle_template->category == ConnectionCategory::kHighVoltage;
  std::uint64_t local_key = bundle == nullptr || one_tension
      ? static_cast<std::uint64_t>(span.layer)
      : (bundle->placement_key == 0
             ? static_cast<std::uint64_t>(bundle->bundle_template_id)
             : bundle->placement_key);
  if (pole_a != nullptr && pole_b != nullptr) {
    Vec3d first = pole_a->world_transform.position;
    Vec3d second = pole_b->world_transform.position;
    if (std::tie(second.x, second.y, second.z) < std::tie(first.x, first.y, first.z)) {
      std::swap(first, second);
    }
    for (double component : {first.x, first.y, first.z, second.x, second.y, second.z}) {
      local_key = support::hash_combine(local_key, std::bit_cast<std::uint64_t>(component));
    }
    // The poles carry the world layer, so neighbouring spans sag alike and
    // distant stretches differ. Port placement must not reach it: a lateral
    // offset moves the cable, not the stretch of road it belongs to.
    sag_variation_context.world_position = ScaleVec(first + second, 0.5);
  }
  // The lane is read from the index: a sag key must not cost what the world holds.
  const auto held = view.backbone_index().span_bindings_by_span.find(span.id);
  if (!one_tension && held != view.backbone_index().span_bindings_by_span.end() && !held->second.empty() &&
      held->second.front() < view.backbone().span_bindings.size()) {
    local_key = support::hash_combine(
        local_key,
        static_cast<std::uint64_t>(
            view.backbone().span_bindings[held->second.front()].lane_index));
  }
  sag_variation_context.flow_key = local_key;
  sag_variation_context.local_key = local_key;
  VariationSettings pulled = view.variation_settings();
  pulled.flow_bias_scale = 1.0;
  inputs.sag_variation = EvaluateHierarchicalVariation(pulled, sag_variation_context);
  const double spread = view.variation_settings().sag_variation_scale;
  const double sag_multiplier =
      bundle_template != nullptr ? ScaleFromDraw(inputs.sag_variation.final_value, spread) : 1.0;
  // A slack cable swings to whichever side it was last pulled from.
  constexpr double kMostLean = 0.2;
  if (bundle_template != nullptr && !one_tension) {
    inputs.sag_lean = kMostLean * DrawAt(view.variation_settings(), sag_variation_context.world_position,
                                         support::hash_combine(local_key, 0x6C65616Eull));
  }
  inputs.effective_sag_ratio =
      (view.geometry_settings().sag_enabled && inputs.basis_length > kLengthToleranceM) ? (sag_ratio * sag_multiplier) : 0.0;
  return inputs;
}

} // namespace city::wire
