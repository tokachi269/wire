#include "city/wire/coord_utils.hpp"
#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"

#include "../generation/backbone/curve_parts.hpp"
#include "../generation/backbone/emit_shared.hpp"
#include "../generation/backbone/route_support.hpp"
#include "../generation/backbone/span_visual_assembly.hpp"
#include "../support/hash_mix.hpp"
#include "route_bundle_variation_validation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace city::wire {

namespace {

constexpr std::uint64_t kJavascriptExactIntegerMask = (std::uint64_t{1} << 53) - 1;

std::uint64_t rule_seed(std::uint64_t route_seed, std::size_t rule_ordinal,
                        BundleTemplateId template_id, int instance_ordinal) {
  std::uint64_t seed = support::hash_combine(route_seed, static_cast<std::uint64_t>(rule_ordinal));
  seed = support::hash_combine(seed, static_cast<std::uint64_t>(template_id));
  return support::hash_combine(seed, static_cast<std::uint64_t>(instance_ordinal));
}

struct Range {
  double low = 0.0;
  double high = 0.0;
};

// A cable already seated on this route: how far out, how high, and how near it
// lets another come.
struct Seat {
  double out_m = 0.0;
  double height_m = 0.0;
  double clear_m = 0.0;
};

double draw_share(std::uint64_t seed, std::uint64_t work) {
  constexpr double kInv = 1.0 / static_cast<double>(std::uint64_t{1} << 53);
  return static_cast<double>(support::splitmix64(support::hash_combine(seed, work)) >> 11) * kInv;
}

// Each route keeps to its own part of what the rule allows. Filling the whole of
// it every time makes any two streets drawn by one rule look alike.
Range own_part(std::uint64_t seed, const Range& allowed) {
  constexpr double kLeastPart = 0.3;
  const double whole = allowed.high - allowed.low;
  const double width = whole * std::lerp(kLeastPart, 1.0, draw_share(seed, 1));
  const double low = allowed.low + (whole - width) * draw_share(seed, 2);
  return {low, low + width};
}

// The heights nothing seated this far out stands in the way of.
std::vector<Range> open_heights(const std::vector<Seat>& taken, double out_m, const Range& heights,
                                double clear_m) {
  std::vector<Range> open{heights};
  for (const Seat& seat : taken) {
    const double apart = std::max(clear_m, seat.clear_m);
    if (std::abs(seat.out_m - out_m) > apart - kLengthToleranceM) continue;
    std::vector<Range> left{};
    for (const Range& part : open) {
      const double below = std::min(part.high, seat.height_m - apart);
      const double above = std::max(part.low, seat.height_m + apart);
      if (part.low <= below) left.push_back({part.low, below});
      if (above <= part.high) left.push_back({above, part.high});
    }
    open = std::move(left);
  }
  return open;
}

// Shares that lie far from each other for lines that follow one another. Drawn
// freely, some routes would have them all at one place.
double spread_share(std::uint64_t route_seed, std::size_t rule_ordinal, int instance_ordinal) {
  constexpr double kLinesApart = 0.6180339887498949;
  constexpr double kKindsApart = 0.37;
  const double share = draw_share(route_seed, 5) + kKindsApart * static_cast<double>(rule_ordinal) +
                       kLinesApart * static_cast<double>(instance_ordinal);
  return share - std::floor(share);
}

// Every owner hangs its cable at a distance of its own. Seated one above the
// other they would look like a single line from the road below. Where the heights
// there are taken the next distance is tried, and once all are the stack grows
// taller rather than the arm longer: first over all the heights allowed, then
// above them.
Seat take_seat(std::vector<Seat>* taken, std::uint64_t seed, Range heights, const Range& allowed, const Range& reach,
               double reach_share, double clear_m) {
  const bool height_free = heights.high - heights.low > kLengthToleranceM;
  const double width_m = reach.high - reach.low;
  const double first_m = width_m * reach_share;
  const int places = clear_m > kLengthToleranceM ? static_cast<int>(width_m / clear_m) + 1 : 1;
  double out_m = reach.low + first_m;
  std::vector<Range> open = open_heights(*taken, out_m, heights, clear_m);
  for (int tried = 1; open.empty(); ++tried) {
    if (tried < places) {
      out_m = reach.low + std::fmod(first_m + tried * clear_m, width_m);
    } else if (height_free) {
      tried = 0;
      out_m = reach.low + first_m;
      heights = heights.low > allowed.low || heights.high < allowed.high
                    ? allowed
                    : Range{allowed.low, heights.high + clear_m};
    } else {
      open.push_back(heights);
      break;
    }
    open = open_heights(*taken, out_m, heights, clear_m);
  }
  double room = 0.0;
  for (const Range& part : open) room += part.high - part.low;
  double at = room * draw_share(seed, 3);
  double height_m = open.back().high;
  for (const Range& part : open) {
    if (at <= part.high - part.low) {
      height_m = part.low + at;
      break;
    }
    at -= part.high - part.low;
  }
  taken->push_back({out_m, height_m, clear_m});
  return taken->back();
}

// A route drawn off another runs on along lines that were already up, and leaves
// out a kind that could not come along. Those count toward the lines it was asked
// for, so it puts up only the rest itself.
void leave_out_shared_lines(const CoreView& view, const SavedBackboneBundleVariation& route,
                            const std::vector<BackboneBundleSpec>& drawn_with,
                            std::vector<BackboneBundleSpec>* wanted) {
  std::unordered_set<ObjectId> own{};
  std::unordered_set<std::uint64_t> own_keys{};
  std::set<BundleTemplateId> own_kinds{};
  std::set<ObjectId> edges{};
  const BackboneIndex& index = view.backbone_index();
  for (const SavedBackboneBundleVariationInstance& instance : route.instances) {
    own.insert(instance.bundle_id);
    own_keys.insert(instance.placement_key);
    own_kinds.insert(view.bundles().find(instance.bundle_id)->bundle_template_id);
    const auto on = index.bundle_edge.find(instance.bundle_id);
    if (on != index.bundle_edge.end()) edges.insert(on->second.begin(), on->second.end());
  }

  // Only a line that was up first and stays alongside the whole way was shared;
  // one that joins or leaves midway stands in for nothing.
  std::map<BundleTemplateId, int> shared{};
  bool first_edge = true;
  std::unordered_set<ObjectId> alongside{};
  for (ObjectId edge_id : edges) {
    const auto on_edge = index.edge_bundles.find(edge_id);
    if (on_edge == index.edge_bundles.end()) continue;
    std::unordered_set<ObjectId> here{};
    for (ObjectId edge_bundle_id : on_edge->second) {
      const SavedBackboneEdgeBundle* row = view.backbone_edge_bundle(edge_bundle_id);
      if (row == nullptr || own.contains(row->bundle_id)) continue;
      if (first_edge || alongside.contains(row->bundle_id)) here.insert(row->bundle_id);
    }
    alongside = std::move(here);
    first_edge = false;
  }
  for (ObjectId bundle_id : alongside) {
    const auto* owner = view.backbone_bundle_variation_for_bundle(bundle_id);
    if (owner != nullptr && owner->variation_id > route.variation_id) continue;
    ++shared[view.bundles().find(bundle_id)->bundle_template_id];
  }

  std::map<BundleTemplateId, int> asked{};
  for (const BackboneBundleSpec& spec : *wanted) ++asked[spec.bundle_template_id];
  std::map<BundleTemplateId, int> spare{};
  for (const auto& [kind, count] : asked) {
    if (own_kinds.contains(kind)) {
      spare[kind] = std::min(shared[kind], count - 1);
    } else if (std::ranges::any_of(drawn_with, [kind](const BackboneBundleSpec& spec) {
                 return spec.bundle_template_id == kind;
               })) {
      spare[kind] = count;
    }
  }
  for (const bool give_up_own : {false, true}) {
    std::erase_if(*wanted, [&](const BackboneBundleSpec& spec) {
      int& left = spare[spec.bundle_template_id];
      if (left == 0 || (!give_up_own && own_keys.contains(spec.placement_key))) return false;
      --left;
      return true;
    });
  }
}

// The lines of a route that come and go, as its own recipe names them.
std::map<std::uint64_t, BackboneBundleSpec> lines_that_come_and_go(
    const CoreState& state, const RouteBundleVariationInput& descriptor) {
  std::map<std::uint64_t, BackboneBundleSpec> lines{};
  for (const BackboneBundleSpec& spec : state.ResolveRouteBundleVariation(descriptor).value) {
    if (spec.comes_and_goes) lines.emplace(spec.placement_key, spec);
  }
  return lines;
}

bool runs_beside(const CoreView& view, ObjectId bundle_id, std::uint64_t line) {
  const BackboneIndex& index = view.backbone_index();
  const auto on = index.bundle_edge.find(bundle_id);
  return on != index.bundle_edge.end() && std::ranges::any_of(on->second, [&](ObjectId edge_id) {
    const SavedBackboneEdge* edge = view.backbone_edge(edge_id);
    const SavedBackboneNode* a = edge == nullptr ? nullptr : view.backbone_node(edge->node_a);
    const SavedBackboneNode* b = edge == nullptr ? nullptr : view.backbone_node(edge->node_b);
    return a != nullptr && b != nullptr &&
           LineRunsAt(view.variation_settings(), ScaleVec(a->position + b->position, 0.5), line);
  });
}

} // namespace

EditResult<bool> detail::validate_route_bundle_variation_descriptor(
    const CoreState& state, const RouteBundleVariationInput& input) {
  EditResult<bool> result{};
  if (state.view().pole_types().find(input.pole_type_id) ==
      state.view().pole_types().end()) {
    result.error =
        "core invalid input: route bundle variation pole template is missing";
    return result;
  }
  if (input.preferred_side_sign < -1 || input.preferred_side_sign > 1) {
    result.error =
        "core invalid input: preferred side sign must be -1, 0, or +1";
    return result;
  }
  if (input.rules.empty()) {
    result.error = "core invalid input: route bundle variation rules are empty";
    return result;
  }
  std::set<std::pair<BundleTemplateId, int>> effective_groups{};
  for (const RandomBackboneBundleRule& rule : input.rules) {
    const auto template_it =
        state.view().bundle_templates().find(rule.bundle_template_id);
    if (template_it == state.view().bundle_templates().end()) {
      result.error =
          "core invalid input: route bundle variation bundle template is missing";
      return result;
    }
    if (rule.min_instances < 0 || rule.max_instances < rule.min_instances ||
        !std::isfinite(rule.height_min_m) ||
        !std::isfinite(rule.height_max_m) ||
        rule.height_max_m < rule.height_min_m ||
        !std::isfinite(rule.lateral_abs_min_m) ||
        !std::isfinite(rule.lateral_abs_max_m) ||
        rule.lateral_abs_min_m < 0.0 ||
        rule.lateral_abs_max_m < rule.lateral_abs_min_m ||
        rule.conductor_count < 0) {
      result.error =
          "core invalid input: route bundle variation rule is invalid";
      return result;
    }
    const BundleTemplate& bundle_template = template_it->second;
    const int conductor_count = rule.conductor_count > 0
                                    ? rule.conductor_count
                                    : bundle_template.default_count;
    if (conductor_count <= 0 ||
        (bundle_template.count_rule == BundleCountRuleKind::kFixed &&
         conductor_count != bundle_template.fixed_count) ||
        (bundle_template.count_rule == BundleCountRuleKind::kRange &&
         (conductor_count < bundle_template.min_count ||
          conductor_count > bundle_template.max_count))) {
      result.error =
          "core invalid input: route bundle variation conductor count is invalid";
      return result;
    }
    if (!effective_groups
             .emplace(rule.bundle_template_id, conductor_count)
             .second) {
      result.error =
          "core invalid input: route bundle variation effective rule group is duplicated";
      return result;
    }
  }
  result.ok = true;
  result.value = true;
  return result;
}

const SavedBackboneBundleVariation*
CoreState::backbone_bundle_variation_for_bundle(ObjectId bundle_id) const {
  for (const SavedBackboneBundleVariation& variation :
       authoritative_.backbone_bundle_variations) {
    const auto found = std::ranges::find_if(
        variation.instances,
        [&](const SavedBackboneBundleVariationInstance& instance) {
          return instance.bundle_id == bundle_id;
        });
    if (found != variation.instances.end()) return &variation;
  }
  return nullptr;
}

EditResult<ResolveBranchPickResult>
CoreState::ResolveBackboneBundleVariationBranchPick(
    ObjectId variation_id, const PickResult& pick) {
  EditResult<ResolveBranchPickResult> result{};
  const auto variation = std::ranges::find_if(
      authoritative_.backbone_bundle_variations,
      [variation_id](const SavedBackboneBundleVariation& candidate) {
        return candidate.variation_id == variation_id;
      });
  if (variation == authoritative_.backbone_bundle_variations.end()) {
    result.error = "core invalid input: backbone Bundle variation not found";
    return result;
  }
  ResolveBranchPickOptions options{};
  options.create_midair_node = true;
  options.create_midair_node_set = true;
  options.selected_bundle_template_ids.reserve(variation->instances.size());
  for (const SavedBackboneBundleVariationInstance& instance :
       variation->instances) {
    const Bundle* bundle = view().bundles().find(instance.bundle_id);
    if (bundle == nullptr || bundle->placement_key != instance.placement_key) {
      result.error =
          "backbone invalid input: variation branch scope has stale Bundle identity";
      return result;
    }
    options.selected_bundle_template_ids.push_back(bundle->bundle_template_id);
  }
  if (options.selected_bundle_template_ids.empty()) {
    result.error =
        "backbone unsupported: variation branch scope has no live Bundle instances";
    return result;
  }
  return ResolveBranchPick(pick, options);
}

EditResult<std::vector<BackboneBundleSpec>>
CoreState::ResolveRouteBundleVariation(const RouteBundleVariationInput& input) const {
  EditResult<std::vector<BackboneBundleSpec>> result{};
  const EditResult<bool> descriptor =
      detail::validate_route_bundle_variation_descriptor(*this, input);
  if (!descriptor.ok) {
    result.error = descriptor.error;
    return result;
  }
  const PoleTypeDefinition* pole_type = find_pole_type(input.pole_type_id);

  int side_sign = input.preferred_side_sign;
  if (side_sign == 0) {
    for (const RandomBackboneBundleRule& rule : input.rules) {
      const BundleTemplate* bundle_template = find_bundle_template(rule.bundle_template_id);
      if (bundle_template == nullptr) {
        continue;
      }
      const int lane_count = bundle_template->count_rule == BundleCountRuleKind::kFixed
          ? bundle_template->fixed_count
          : (rule.conductor_count > 0 ? rule.conductor_count : bundle_template->default_count);
      const auto bands = generation::backbone::SelectPortPlacementBands(
          *pole_type, bundle_template->category, bundle_template->default_layer, lane_count);
      if (!bands.ok) {
        continue;
      }
      const auto non_center = std::ranges::find_if(bands.value, [](const PortPlacementBand& band) {
        return std::abs(band.lateral_center_m) > kLengthToleranceM;
      });
      if (non_center != bands.value.end()) {
        side_sign = non_center->lateral_center_m < 0.0 ? -1 : 1;
        break;
      }
    }
    if (side_sign == 0) {
      side_sign = -1;
    }
  }

  std::vector<Seat> seats{};
  std::vector<BackboneBundleSpec> resolved{};
  std::unordered_set<std::uint64_t> placement_keys{};
  for (std::size_t rule_ordinal = 0; rule_ordinal < input.rules.size(); ++rule_ordinal) {
    const RandomBackboneBundleRule& rule = input.rules[rule_ordinal];
    const BundleTemplate* bundle_template = find_bundle_template(rule.bundle_template_id);
    if (bundle_template == nullptr) {
      result.error =
          "core internal: structurally valid variation lost Bundle template";
      return result;
    }
    const int conductor_count = rule.conductor_count > 0
        ? rule.conductor_count : bundle_template->default_count;

    for (int instance_ordinal = 0; instance_ordinal < rule.max_instances; ++instance_ordinal) {
      const std::uint64_t base_seed = rule_seed(input.route_seed, rule_ordinal,
                                                rule.bundle_template_id, instance_ordinal);
      const auto bands = generation::backbone::SelectPortPlacementBands(
          *pole_type, bundle_template->category, bundle_template->default_layer, conductor_count);
      if (!bands.ok) {
        result.error = bands.error;
        return result;
      }
      // How far this category's arm reaches on this pole. The rule asks for a
      // place within it; the pole decides the limit.
      double reach_m = 0.0;
      double clear_m = 0.0;
      for (const PortPlacementBand& band : bands.value) {
        reach_m = std::max({reach_m, std::abs(band.lateral_min_m), std::abs(band.lateral_max_m)});
        clear_m = std::max(clear_m, band.min_spacing_m);
      }
      // An axis the rule pinned to one value keeps that value exactly.
      Range reach{rule.lateral_abs_min_m, rule.lateral_abs_min_m};
      if (rule.lateral_abs_max_m - rule.lateral_abs_min_m > kLengthToleranceM) {
        const double off_shaft_m = kShaftReachM + generation::backbone::route_support::kSeatPitchM;
        reach = {std::max(rule.lateral_abs_min_m, off_shaft_m), std::max(rule.lateral_abs_max_m, reach_m)};
      }
      const Range allowed{rule.height_min_m, rule.height_max_m};
      const Seat seat = take_seat(&seats, base_seed,
                                  own_part(support::hash_combine(input.route_seed, rule_ordinal), allowed), allowed,
                                  reach, spread_share(input.route_seed, rule_ordinal, instance_ordinal), clear_m);
      const double height_m = seat.height_m;
      const double lateral_m = static_cast<double>(side_sign) * seat.out_m;

      std::uint64_t placement_key = support::hash_combine(base_seed, 0x504c4143454d454eull) &
                                    kJavascriptExactIntegerMask;
      if (placement_key == 0) {
        placement_key = 1;
      }
      if (!placement_keys.insert(placement_key).second) {
        result.error = "core internal: route bundle variation placement key collision";
        return result;
      }
      BackboneBundleSpec spec{};
      spec.bundle_template_id = rule.bundle_template_id;
      spec.placement_key = placement_key;
      spec.layer = bundle_template->default_layer;
      spec.count = conductor_count;
      spec.placement_explicit = true;
      spec.height_m = height_m;
      spec.lateral_m = lateral_m;
      spec.spacing_m = bundle_template->default_spacing_m;
      spec.comes_and_goes = instance_ordinal >= rule.min_instances;
      resolved.push_back(spec);
    }
  }

  result.value = std::move(resolved);
  result.ok = true;
  return result;
}

EditResult<bool> CoreState::finalize_bundle_variation(const SavedBackboneBundleVariation& route,
                                                      const ChangeSet& change) {
  // Topology edits temporarily release recipe ownership. Rebuild the affected
  // sections once their exact scope is known, before publishing the trial.
  EditResult<bool> result{};
  const auto current = view();
  const auto& index = runtime_.relation_index.spans_by_bundle;
  // What this edit drew, and what meets it at a pole: an end that becomes a pass
  // through changes how the lines there are drawn. Drawing the whole route again
  // would grow with the route on every click.
  const bool drew_everything = runtime_.visual_part_update.whole_cache;
  std::unordered_set<ObjectId> touched_poles;
  auto note_poles_of = [&](ObjectId span_id) {
    const Span* span = current.spans().find(span_id);
    if (span == nullptr) return;
    for (ObjectId port_id : {span->port_a_id, span->port_b_id}) {
      const Port* port = current.ports().find(port_id);
      if (port != nullptr) touched_poles.insert(port->owner_pole_id);
    }
  };
  for (ObjectId span_id : runtime_.redrawn_spans) note_poles_of(span_id);
  // The lines that meet the edit are read off the poles it drew: asking the
  // route which of its spans those are would grow with the route on every click.
  std::unordered_map<ObjectId, std::vector<ObjectId>> met_by_bundle;
  if (!drew_everything) {
    const RelationIndex& relations = runtime_.relation_index;
    const ConnectionIndex& connections = runtime_.connection_index;
    auto note_span = [&](ObjectId span_id) {
      const Span* span = current.spans().find(span_id);
      if (span == nullptr || span->bundle_id == kInvalidObjectId) return;
      met_by_bundle[span->bundle_id].push_back(span_id);
    };
    for (ObjectId span_id : runtime_.redrawn_spans) note_span(span_id);
    for (ObjectId pole_id : touched_poles) {
      const auto ports = relations.ports_by_pole.find(pole_id);
      if (ports == relations.ports_by_pole.end()) continue;
      for (ObjectId port_id : ports->second) {
        const auto at_port = connections.spans_by_port.find(port_id);
        if (at_port == connections.spans_by_port.end()) continue;
        for (ObjectId span_id : at_port->second) note_span(span_id);
      }
    }
    for (auto& [bundle_id, found] : met_by_bundle) {
      std::sort(found.begin(), found.end());
      found.erase(std::unique(found.begin(), found.end()), found.end());
    }
  }
  std::vector<ObjectId> spans;
  for (const auto& instance : route.instances) {
    if (!generation::backbone::route_member_count(current, instance.bundle_id)) continue;
    if (!drew_everything) {
      const auto met = met_by_bundle.find(instance.bundle_id);
      if (met == met_by_bundle.end()) continue;
      spans.insert(spans.end(), met->second.begin(), met->second.end());
      continue;
    }
    const auto it = index.find(instance.bundle_id);
    if (it == index.end()) continue;
    spans.insert(spans.end(), it->second.begin(), it->second.end());
  }
  if (!spans.empty()) {
    generation::backbone::VisualCurvePartScope scope{};
    auto visuals = generation::backbone::make_visual_curve_parts(*this, {}, spans, nullptr, &scope);
    if (!visuals.ok) {
      result.error = std::move(visuals.error);
      return result;
    }
    if (scope.changed_spans.empty()) {
      cache_visual_curve_parts(std::move(visuals.value));
    } else {
      merge_visual_curve_parts(scope.changed_spans, scope.affected_nodes, std::move(visuals.value));
    }
  }
  // The variation's own consistency, not the whole world's geometry: the full
  // check walks every cache and grows with the world on each edit.
  for (const auto& issue : ValidateEditScope(change).issues) {
    if (issue.severity == ValidationSeverity::kError) {
      result.error = "backbone invalid input: variation validation failed: " + issue.code + ": " + issue.message;
      return result;
    }
  }
  result.ok = result.value = true;
  return result;
}

EditResult<GenerateBackboneBundleVariationResult>
CoreState::GenerateBackboneBundleVariation(
    const BackboneSpec& spec,
    const RouteBundleVariationInput& descriptor) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.GenerateBackboneBundleVariation(spec, descriptor); });
  }
  EditResult<GenerateBackboneBundleVariationResult> result{};
  auto reject = [&](std::string error) {
    result.error = std::move(error);
    result.classify_error();
    return result;
  };
  if (!spec.bundles.empty()) {
    return reject("backbone invalid input: variation generation owns concrete Bundle specs");
  }
  if (spec.pole_type_id != kInvalidPoleTypeId &&
      spec.pole_type_id != descriptor.pole_type_id) {
    return reject("backbone invalid input: variation generation pole type mismatch");
  }

  CoreState trial(*this);
  EditResult<std::vector<BackboneBundleSpec>> resolved =
      trial.ResolveRouteBundleVariation(descriptor);
  if (!resolved.ok) return reject(resolved.error);
  if (resolved.value.empty()) {
    return reject("backbone unsupported: variation generation resolved no concrete Bundles");
  }
  BackboneSpec concrete = spec;
  concrete.pole_type_id = descriptor.pole_type_id;
  concrete.bundles = resolved.value;
  EditResult<GenerateBundleFromPathResult> generated =
      trial.generate_from_backbone_here(concrete);
  if (!generated.ok) return reject(generated.error);

  SavedBackboneBundleVariation variation{};
  variation.descriptor = descriptor;
  for (ObjectId bundle_id : generated.value.bundle_ids) {
    const Bundle* bundle = trial.view().bundles().find(bundle_id);
    if (bundle == nullptr) {
      return reject("backbone internal: variation generation placement identity mismatch");
    }
    // A lane that joined a line already on the pole keeps that line's identity,
    // so this route owns only the lines it put up itself.
    if (view().bundles().find(bundle_id) != nullptr) continue;
    variation.instances.push_back({bundle->placement_key, bundle_id});
  }
  if (variation.instances.empty()) {
    // Every lane ran on along a line already up, so the route those lines belong
    // to has grown and there is no second route to keep.
    for (ObjectId bundle_id : generated.value.bundle_ids) {
      const auto* owner = trial.view().backbone_bundle_variation_for_bundle(bundle_id);
      if (owner == nullptr) continue;
      variation = *owner;
      break;
    }
  } else {
    variation.variation_id = trial.identity_.id_generator.next();
    std::sort(variation.instances.begin(), variation.instances.end(),
              [](const auto& a, const auto& b) {
                return a.placement_key < b.placement_key;
              });
    trial.authoritative_.backbone_bundle_variations.push_back(variation);
  }
  const auto finalized = trial.finalize_bundle_variation(variation, generated.change_set);
  if (!finalized.ok) return reject(finalized.error);
  publish_trial_state(trial);
  result.ok = true;
  result.value.variation_id = variation.variation_id;
  result.value.generation = std::move(generated.value);
  result.change_set = std::move(generated.change_set);
  return result;
}

EditResult<GenerateBundleFromPathResult>
CoreState::ExtendBackboneBundleVariation(
    ObjectId variation_id, const BackboneSpec& spec) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ExtendBackboneBundleVariation(variation_id, spec); });
  }
  EditResult<GenerateBundleFromPathResult> result{};
  CoreState trial(*this);
  auto reject = [&](std::string error) {
    result.error = std::move(error);
    result.classify_error();
    return result;
  };
  auto variation_it = std::ranges::find_if(
      trial.authoritative_.backbone_bundle_variations,
      [variation_id](const SavedBackboneBundleVariation& value) {
        return value.variation_id == variation_id;
      });
  if (variation_it ==
      trial.authoritative_.backbone_bundle_variations.end()) {
    return reject("core invalid input: backbone Bundle variation not found");
  }
  SavedBackboneBundleVariation updated = *variation_it;
  if (!spec.bundles.empty()) {
    return reject(
        "backbone invalid input: variation extension membership is Core-owned");
  }
  if (updated.instances.empty()) {
    return reject(
        "backbone unsupported: variation extension requires a live exact scope");
  }

  BackboneSpec concrete = spec;
  if (concrete.pole_type_id == kInvalidPoleTypeId) {
    concrete.pole_type_id = updated.descriptor.pole_type_id;
  } else if (concrete.pole_type_id != updated.descriptor.pole_type_id) {
    return reject(
        "backbone invalid input: variation extension pole type mismatch");
  }
  std::map<std::uint64_t, BackboneBundleSpec> not_up =
      lines_that_come_and_go(trial, updated.descriptor);
  const std::map<std::uint64_t, BackboneBundleSpec> ours_come_and_go = not_up;
  auto carry_bundle = [&](const Bundle& bundle, bool comes_and_goes) {
    const BundleTemplate* bundle_template =
        trial.find_bundle_template(bundle.bundle_template_id);
    if (bundle_template == nullptr) return false;
    BackboneBundleSpec bundle_spec{};
    bundle_spec.bundle_template_id = bundle.bundle_template_id;
    bundle_spec.placement_key = bundle.placement_key;
    bundle_spec.layer = bundle_template->default_layer;
    bundle_spec.count = bundle.conductor_count;
    bundle_spec.placement_explicit = bundle.placement_explicit;
    bundle_spec.height_m = bundle.height_m;
    bundle_spec.lateral_m = bundle.lateral_m;
    bundle_spec.spacing_m = bundle.spacing_override_m;
    bundle_spec.source_bundle_id = bundle.id;
    bundle_spec.existing_bundle_id = bundle.id;
    bundle_spec.comes_and_goes = comes_and_goes;
    concrete.bundles.push_back(bundle_spec);
    return true;
  };
  std::unordered_set<ObjectId> own{};
  for (const SavedBackboneBundleVariationInstance& instance :
       updated.instances) {
    const Bundle* bundle = trial.view().bundles().find(instance.bundle_id);
    if (bundle == nullptr || bundle->placement_key != instance.placement_key) {
      return reject(
          "backbone invalid input: variation extension exact scope is stale");
    }
    own.insert(bundle->id);
  }
  variation_it->instances.clear();

  // A line this route joined belongs to the route that put it up, but it runs on
  // with this one, and leaving it out of the extension would thin the line.
  std::vector<std::pair<std::size_t,
                        std::vector<SavedBackboneBundleVariationInstance>>>
      released{};
  // Generation refuses a Bundle another variation owns, so its owner lets go for
  // this draw and takes it back once the lines are up.
  auto release_scope_of = [&](ObjectId bundle_id) {
    auto& variations = trial.authoritative_.backbone_bundle_variations;
    for (std::size_t i = 0; i < variations.size(); ++i) {
      const bool holds = std::ranges::any_of(
          variations[i].instances,
          [bundle_id](const SavedBackboneBundleVariationInstance& instance) {
            return instance.bundle_id == bundle_id;
          });
      if (!holds) continue;
      released.emplace_back(i, std::move(variations[i].instances));
      variations[i].instances.clear();
      return;
    }
  };
  std::vector<ObjectId> on_line{};
  const BackboneIndex& index = trial.view().backbone_index();
  auto bundle_on_edge = [&](ObjectId edge_bundle_id) {
    const auto position = index.edge_bundle_positions.find(edge_bundle_id);
    if (position == index.edge_bundle_positions.end()) return kInvalidObjectId;
    return trial.view().backbone().edge_bundles[position->second].bundle_id;
  };
  for (const BackboneInputSpec::NodeSpec& node_spec : spec.path.node_specs) {
    const SavedBackboneNode* node = trial.view().backbone_node(node_spec.node_id);
    if (node == nullptr) {
      node = trial.view().backbone_node_for_pole(node_spec.node_id);
    }
    if (node == nullptr) continue;
    const auto incident = index.node_edges.find(node->node_id);
    if (incident == index.node_edges.end()) continue;
    for (ObjectId edge_id : incident->second) {
      const auto on_edge = index.edge_bundles.find(edge_id);
      if (on_edge == index.edge_bundles.end()) continue;
      const bool ours = std::ranges::any_of(on_edge->second, [&](ObjectId id) {
        return own.contains(bundle_on_edge(id));
      });
      if (!ours) continue;
      for (ObjectId edge_bundle_id : on_edge->second) {
        const ObjectId bundle_id = bundle_on_edge(edge_bundle_id);
        if (bundle_id == kInvalidObjectId ||
            std::ranges::find(on_line, bundle_id) != on_line.end()) continue;
        on_line.push_back(bundle_id);
      }
    }
  }
  // Another route may have run on with only some of this one's lines. The rest
  // never reach that end, so only those that come and go can start from it.
  for (const SavedBackboneBundleVariationInstance& instance : updated.instances) {
    const bool comes_and_goes = ours_come_and_go.contains(instance.placement_key);
    not_up.erase(instance.placement_key);
    if (!comes_and_goes && !on_line.empty() &&
        std::ranges::find(on_line, instance.bundle_id) == on_line.end()) continue;
    if (!carry_bundle(*trial.view().bundles().find(instance.bundle_id), comes_and_goes)) {
      return reject(
          "backbone invalid input: variation extension Bundle template is missing");
    }
  }
  for (ObjectId bundle_id : on_line) {
    if (own.contains(bundle_id)) continue;
    const Bundle* bundle = trial.view().bundles().find(bundle_id);
    if (bundle == nullptr) continue;
    const auto* owner = trial.view().backbone_bundle_variation_for_bundle(bundle_id);
    if (!carry_bundle(*bundle, owner != nullptr &&
                                   lines_that_come_and_go(trial, owner->descriptor)
                                       .contains(bundle->placement_key))) continue;
    // It stands in for one this route would otherwise put up itself.
    const auto stood_in_for = std::ranges::find_if(not_up, [bundle](const auto& line) {
      return line.second.bundle_template_id == bundle->bundle_template_id;
    });
    if (stood_in_for != not_up.end()) not_up.erase(stood_in_for);
    release_scope_of(bundle_id);
  }
  for (const auto& [key, line] : not_up) concrete.bundles.push_back(line);

  EditResult<GenerateBundleFromPathResult> generated =
      trial.generate_from_backbone_here(concrete);
  if (!generated.ok) return reject(generated.error);
  for (auto& [variation_index, instances] : released) {
    trial.authoritative_.backbone_bundle_variations[variation_index].instances =
        std::move(instances);
  }

  for (const SavedBackboneBundleVariationInstance& instance :
       updated.instances) {
    const Bundle* bundle = trial.view().bundles().find(instance.bundle_id);
    if (bundle == nullptr || bundle->placement_key != instance.placement_key) {
      return reject(
          "backbone internal: variation extension changed exact Bundle identity");
    }
  }
  for (ObjectId bundle_id : generated.value.bundle_ids) {
    const Bundle* bundle = trial.view().bundles().find(bundle_id);
    if (bundle != nullptr && view().bundles().find(bundle_id) == nullptr) {
      updated.instances.push_back({bundle->placement_key, bundle_id});
    }
  }
  std::ranges::sort(updated.instances, {}, &SavedBackboneBundleVariationInstance::placement_key);
  auto placeholder = std::ranges::find_if(
      trial.authoritative_.backbone_bundle_variations,
      [variation_id](const SavedBackboneBundleVariation& value) {
        return value.variation_id == variation_id;
      });
  if (placeholder ==
      trial.authoritative_.backbone_bundle_variations.end()) {
    return reject(
        "backbone internal: variation extension ownership scope is missing");
  }
  *placeholder = std::move(updated);
  const auto finalized = trial.finalize_bundle_variation(*placeholder, generated.change_set);
  if (!finalized.ok) return reject(finalized.error);
  publish_trial_state(trial);
  return generated;
}

EditResult<bool> CoreState::ApplyBackboneBundleVariation(
    ObjectId variation_id,
    const RouteBundleVariationInput& descriptor) {
  if (history_.enabled && !history_.preview) {
    return commit_edit([&](CoreState& trial) { return trial.ApplyBackboneBundleVariation(variation_id, descriptor); });
  }
  EditResult<bool> result{};
  auto reject = [&](std::string error) {
    result.error = std::move(error);
    result.classify_error();
    return result;
  };
  if (view().backbone_bundle_variation(variation_id) == nullptr) {
    return reject("core invalid input: backbone Bundle variation not found");
  }

  CoreState trial = *this;
  auto variation_it = std::ranges::find_if(
      trial.authoritative_.backbone_bundle_variations,
      [variation_id](const SavedBackboneBundleVariation& value) {
        return value.variation_id == variation_id;
      });
  if (variation_it ==
      trial.authoritative_.backbone_bundle_variations.end()) {
    return reject("core internal: backbone Bundle variation scope is missing");
  }
  SavedBackboneBundleVariation updated = *variation_it;
  variation_it->instances.clear();
  EditResult<std::vector<BackboneBundleSpec>> resolved =
      trial.ResolveRouteBundleVariation(descriptor);
  if (!resolved.ok) return reject(resolved.error);

  BackboneBundleReconcileInput reconcile{};
  std::map<std::uint64_t, ObjectId> final_bundle_id_by_key{};
  for (const SavedBackboneBundleVariationInstance& instance :
       updated.instances) {
    const Bundle* bundle = trial.view().bundles().find(instance.bundle_id);
    if (bundle == nullptr || bundle->placement_key != instance.placement_key) {
      return reject(
          "backbone invalid input: variation current exact Bundle scope is stale");
    }
    reconcile.current_bundle_ids.push_back(instance.bundle_id);
    final_bundle_id_by_key.emplace(instance.placement_key, instance.bundle_id);
  }

  const EditResult<std::vector<BackboneBundleSpec>> drawn_with =
      trial.ResolveRouteBundleVariation(updated.descriptor);
  if (!drawn_with.ok) return reject(drawn_with.error);
  leave_out_shared_lines(trial.view(), updated, drawn_with.value, &resolved.value);

  std::vector<BackboneBundleSpec> put_up{};
  for (const BackboneBundleSpec& desired : resolved.value) {
    BackboneBundleReconcileEntry entry{};
    entry.desired = desired;
    const BundleTemplate* desired_template =
        trial.find_bundle_template(desired.bundle_template_id);
    if (desired_template == nullptr) {
      return reject(
          "backbone invalid input: variation desired Bundle template is missing");
    }
    // Reconcile uses count=0 to mean "use the fixed template count". The
    // resolver emits the concrete conductor count, so normalize only this API
    // representation before delegating to the generic reconcile operation.
    if (desired_template->count_rule == BundleCountRuleKind::kFixed) {
      entry.desired.count = 0;
    }
    const auto survivor = std::ranges::find_if(
        updated.instances,
        [&](const SavedBackboneBundleVariationInstance& instance) {
          return instance.placement_key == desired.placement_key;
        });
    if (survivor == updated.instances.end()) {
      const int desired_count =
          desired_template->count_rule == BundleCountRuleKind::kFixed
              ? desired_template->fixed_count
              : desired.count;
      // The line that runs furthest tells best where the route goes.
      std::size_t furthest = 0;
      for (const SavedBackboneBundleVariationInstance& candidate :
           updated.instances) {
        const Bundle* bundle = trial.view().bundles().find(candidate.bundle_id);
        if (bundle == nullptr ||
            bundle->bundle_template_id != desired.bundle_template_id ||
            bundle->conductor_count != desired_count) continue;
        const std::size_t length =
            trial.view().backbone_index().bundle_edge.at(bundle->id).size();
        if (length > furthest) {
          furthest = length;
          entry.anchor_bundle_id = bundle->id;
        }
      }
      if (entry.anchor_bundle_id == kInvalidObjectId) {
        return reject(
            "backbone unsupported: zero-instance variation has no live exact membership source");
      }
      if (desired.comes_and_goes &&
          !runs_beside(trial.view(), entry.anchor_bundle_id, desired.placement_key)) continue;
    }
    put_up.push_back(desired);
    reconcile.desired_bundles.push_back(entry);
  }

  std::unordered_set<ObjectId> bundles_before_reconcile{};
  for (const Bundle& bundle : trial.view().bundles().items()) {
    bundles_before_reconcile.insert(bundle.id);
  }
  EditResult<bool> reconciled =
      trial.ReconcileBackboneBundleInstances(reconcile);
  if (!reconciled.ok) return reject(reconciled.error);

  updated.descriptor = descriptor;
  updated.instances.clear();
  for (const BackboneBundleSpec& desired : put_up) {
    auto final_id = final_bundle_id_by_key.find(desired.placement_key);
    if (final_id == final_bundle_id_by_key.end()) {
      for (const Bundle& bundle : trial.view().bundles().items()) {
        if (bundles_before_reconcile.contains(bundle.id) ||
            bundle.placement_key != desired.placement_key ||
            bundle.bundle_template_id != desired.bundle_template_id) {
          continue;
        }
        if (!final_bundle_id_by_key
                 .emplace(desired.placement_key, bundle.id)
                 .second) {
          return reject(
              "backbone internal: variation added placement identity is ambiguous within reconcile scope");
        }
      }
      final_id = final_bundle_id_by_key.find(desired.placement_key);
    }
    const Bundle* matched =
        final_id == final_bundle_id_by_key.end()
            ? nullptr
            : trial.view().bundles().find(final_id->second);
    if (matched == nullptr) {
      return reject(
          "backbone internal: variation final concrete Bundle is missing");
    }
    updated.instances.push_back({matched->placement_key, matched->id});
  }
  std::sort(updated.instances.begin(), updated.instances.end(),
            [](const auto& a, const auto& b) {
              return a.placement_key < b.placement_key;
            });
  auto placeholder = std::ranges::find_if(
      trial.authoritative_.backbone_bundle_variations,
      [variation_id](const SavedBackboneBundleVariation& value) {
        return value.variation_id == variation_id;
      });
  if (placeholder ==
      trial.authoritative_.backbone_bundle_variations.end()) {
    return reject(
        "backbone internal: variation Apply ownership scope is missing");
  }
  *placeholder = std::move(updated);
  const auto finalized = trial.finalize_bundle_variation(*placeholder, reconciled.change_set);
  if (!finalized.ok) return reject(finalized.error);
  publish_trial_state(trial);
  result.ok = true;
  result.value = reconciled.value || !reconciled.change_set.deleted_ids.empty();
  result.change_set = std::move(reconciled.change_set);
  return result;
}

} // namespace city::wire
