#pragma once

#include "city/wire/core_runtime_types.hpp"

#include <algorithm>
#include <iterator>
#include <string>
#include <unordered_set>
#include <vector>

namespace city::wire {

inline std::string part_key_for(const VisualCurvePart& part) {
  std::string key = std::to_string(static_cast<int>(part.kind)) + ":" +
                    std::to_string(static_cast<int>(part.supplemental_kind)) + ":" +
                    std::to_string(part.source_node_id) + ":" + std::to_string(part.source_edge_id) + ":" +
                    std::to_string(part.source_span_id) + ":" + std::to_string(part.source_bundle_id) + ":" +
                    std::to_string(part.bundle_template_id) + ":" + std::to_string(part.lane_index);
  if (part.has_section_key) {
    key += ":s:" + std::to_string(part.section_key.logical_span_id) + ":" +
           std::to_string(part.section_key.edge_bundle_id) + ":" +
           std::to_string(part.section_key.rule_owner_id) + ":" + std::to_string(part.section_key.rule_id) +
           ":" + std::to_string(part.section_key.instance_index);
  } else if (part.section_count > 1) {
    key += ":m:" + std::to_string(part.section_key.instance_index);
  }
  for (ObjectId edge_id : part.incident_edge_ids) {
    key += ":e:" + std::to_string(edge_id);
  }
  if (part.piece_index) key += ":piece:" + std::to_string(part.piece_index);
  return key;
}

inline ObjectId owner_of(const VisualCurvePart& part) { return part.source_span_id; }
inline ObjectId owner_of(const VisualModelInstance& instance) { return instance.owner_pole_id; }

// A later pass can redraw part of the same edit. Cancel intermediate
// additions against this batch of removals, preserving the original before
// image even when it has the same key as its replacement.
template <class T, class Key>
void cancel_intermediate_additions(std::vector<T>& added, std::vector<T>& removed,
                                   std::size_t start, Key key) {
  if (added.empty() || start == removed.size()) return;
  // Few of what waits are of the lines and poles this batch took out, and their keys are slow to spell.
  std::unordered_set<ObjectId> touched;
  for (auto item = removed.begin() + start; item != removed.end(); ++item) touched.insert(owner_of(*item));
  std::unordered_set<std::string> pending;
  for (const T& item : added) {
    if (touched.contains(owner_of(item))) pending.insert(key(item));
  }
  std::unordered_set<std::string> canceled;
  auto first = removed.begin() + start;
  removed.erase(std::remove_if(first, removed.end(), [&](const T& item) {
    auto id = key(item);
    if (!pending.contains(id)) return false;
    canceled.insert(std::move(id));
    return true;
  }), removed.end());
  std::erase_if(added, [&](const T& item) { return touched.contains(owner_of(item)) && canceled.contains(key(item)); });
}

// Puts what a later edit changed after what has not been read yet.
inline void add_visual_part_update(VisualPartUpdate* waiting, VisualPartUpdate next) {
  const auto add = [](auto& added, auto& removed, auto& then_added, auto& then_removed, auto key) {
    const auto start = removed.size();
    std::move(then_removed.begin(), then_removed.end(), std::back_inserter(removed));
    cancel_intermediate_additions(added, removed, start, key);
    std::move(then_added.begin(), then_added.end(), std::back_inserter(added));
  };
  waiting->whole_cache |= next.whole_cache;
  waiting->whole_models |= next.whole_models;
  if (waiting->whole_cache) {
    *waiting = {.whole_cache = true, .whole_models = true};
    return;
  }
  add(waiting->added, waiting->removed, next.added, next.removed, part_key_for);
  if (waiting->whole_models) {
    waiting->models_added.clear();
    waiting->models_removed.clear();
    return;
  }
  add(waiting->models_added, waiting->models_removed, next.models_added, next.models_removed,
      [](const VisualModelInstance& item) { return item.stable_key; });
}

} // namespace city::wire
