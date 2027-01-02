#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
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
  EditRows<SavedBackboneBundleVariation> backbone_bundle_variations{};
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
  ObjectStore<SpanRuntimeState> span_runtime_states{};
  CacheState cache_state{};
  // Told anew by whoever knows the surroundings, so never saved.
  std::shared_ptr<const PoleShareFactors> pole_share_factors = std::make_shared<PoleShareFactors>();
  VisualPartUpdate visual_part_update{};
  // Loaded, laid out and curved, but without models and parts yet.
  std::unordered_set<ObjectId> undrawn_poles{};
  std::unordered_set<ObjectId> undrawn_spans{};
  // The same by square of ground. Some of them may be drawn already, with a neighbour.
  std::map<std::pair<int, int>, std::vector<ObjectId>> undrawn_squares{};
  // Which spans this edit drew again. A route that finishes an edit only has to
  // draw those of its own once more, not every span it owns.
  std::unordered_set<ObjectId> redrawn_spans{};
};

struct CoreStateSessionStorage {
  std::vector<SupportNode> pending_support_nodes{};
  ObjectId next_virtual_support_node_id = 0x9000000000000000ull;
};

struct CoreStateDebugStorage {
  PathDirectionEvaluationDebug last_path_direction_debug{};
  std::vector<PathDirectionEvaluationDebug> path_direction_debug_records{};
  EditMap<ObjectId, PoleOrientationDebugRecord> pole_orientation_debug_records{};
  std::vector<BackboneEdgeOrientation> last_generation_edge_orientations{};
  GenerationTiming last_generation_timing{};
  std::vector<PortResolutionDebugRecord> port_resolution_debug_records{};
  UpdateTiming last_update_timing{};
};

struct EditVersion {
  CoreStateIdentityStorage identity_{};
  CoreStateAuthoritativeStorage authoritative_{};
  CoreStateRuntimeStorage runtime_{};
};

struct EditHistory {
  static constexpr std::size_t limit = 100;
  std::deque<EditVersion> undo;
  std::deque<EditVersion> redo;
  std::unique_ptr<EditVersion> preview;
  // Steps let go at the old end of `undo`.
  std::size_t dropped = 0;
  bool enabled = false;
  bool pending = false;
  // Set while several edits are kept as one step, and once that step is in `undo`.
  bool joining = false;
  bool joined = false;
};

} // namespace city::wire
