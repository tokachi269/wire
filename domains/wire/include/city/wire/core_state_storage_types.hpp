#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "city/wire/core_authoritative_types.hpp"
#include "city/wire/core_state_api_types.hpp"
#include "city/wire/core_runtime_types.hpp"
#include "city/wire/core_state_internal_types.hpp"
#include "city/wire/debug_types.hpp"
#include "city/wire/id.hpp"

namespace city::wire {

// CoreState storage layout. Exposed by the current header shape, but not a stable consumer API.
struct CoreStateIdentityStorage {
  IdGenerator id_generator{};
  std::uint64_t next_data_version = 1;
  std::uint64_t next_generation_session_id = 1;
  std::unordered_map<std::string, std::uint64_t> display_id_counters{};
};

struct CoreStateAuthoritativeStorage {
  EditState edit_state{};
  SavedBackboneGraph backbone{};
  std::vector<SavedBackboneBundleVariation> backbone_bundle_variations{};
  std::unordered_map<PoleTypeId, PoleTypeDefinition> pole_types{};
  std::unordered_map<CableTemplateId, CableTemplate> cable_templates{};
  std::unordered_map<BundleTemplateId, BundleTemplate> bundle_templates{};
  std::unordered_map<AttachmentTemplateId, AttachmentTemplate> attachment_templates{};
  std::unordered_map<ModelAssemblyTemplateId, ModelAssemblyTemplate> model_assembly_templates{};
  ContextProfile context_profile{};
  OverrideState override_state{};
  LayoutSettings layout_settings{};
  GeometrySettings geometry_settings{};
  VisualSettings visual_settings{};
  VariationSettings variation_settings{};
};

struct CoreStateRuntimeStorage {
  ConnectionIndex connection_index{};
  RelationIndex relation_index{};
  BackboneIndex backbone_index{};
  std::unordered_map<ObjectId, SpanRuntimeState> span_runtime_states{};
  CacheState cache_state{};
};

// What a trial has to put back if its edit is rejected. A trial is handed the
// derived caches instead of a copy of them, because they hold every span's
// samples and copying them costs more than the rest of the world together; this
// keeps the share the edit overwrote, so a rejected edit still changes nothing.
struct CacheRollback {
  struct SpanEntries {
    std::optional<SpanLayoutCacheRecord> layout{};
    std::optional<CurveCacheEntry> curve{};
    std::optional<BoundsCacheEntry> bounds{};
    std::optional<SpanVisualCacheEntry> visual{};
    std::optional<SpanRenderCacheEntry> render{};
  };
  // Empty scopes mean the write replaced every part, so the share is the lot.
  struct VisualPartStep {
    std::unordered_set<ObjectId> changed_spans{};
    std::unordered_set<ObjectId> affected_nodes{};
    VisualCurvePartCache share{};
  };
  struct ModelStep {
    std::unordered_set<ObjectId> pole_ids{};
    VisualModelInstanceCache share{};
  };

  std::unordered_map<ObjectId, SpanEntries> spans{};
  std::optional<SupportGroupCache> support_groups{};
  // Each write to a whole cache is undone in turn, newest first, so overlapping
  // writes put back exactly what each of them found.
  std::vector<VisualPartStep> visual_parts{};
  std::vector<ModelStep> models{};
};

// What one undo step puts back: the state, and the per span derived data that
// only a generation could work out again. The drawing is left out and redrawn
// from the rest, which is most of the weight and all of it rebuildable.
struct UndoSnapshot {
  CoreStateIdentityStorage identity{};
  CoreStateAuthoritativeStorage authoritative{};
  CacheState caches{};
};

// The steps stay with the state object they were taken on. A new state starts
// with none however it was built, and assigning a state, which is how a trial
// is taken up, leaves the steps where they are.
struct UndoHistory {
  std::vector<UndoSnapshot> snapshots{};

  UndoHistory() = default;
  ~UndoHistory() = default;
  UndoHistory(const UndoHistory&) {}
  UndoHistory(UndoHistory&&) noexcept {}
  UndoHistory& operator=(const UndoHistory&) { return *this; }
  UndoHistory& operator=(UndoHistory&&) noexcept { return *this; }
};

struct CoreStateSessionStorage {
  std::vector<SupportNode> pending_support_nodes{};
  ObjectId next_virtual_support_node_id = 0x9000000000000000ull;
};

struct CoreStateDebugStorage {
  PathDirectionEvaluationDebug last_path_direction_debug{};
  std::vector<PathDirectionEvaluationDebug> path_direction_debug_records{};
  std::unordered_map<ObjectId, PoleOrientationDebugRecord> pole_orientation_debug_records{};
  std::vector<BackboneEdgeOrientation> last_generation_edge_orientations{};
  GenerationTiming last_generation_timing{};
  std::vector<PortResolutionDebugRecord> port_resolution_debug_records{};
  UpdateTiming last_update_timing{};
};

} // namespace city::wire
