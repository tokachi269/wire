#pragma once

#include "city/wire/core_state.hpp"

#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace city::wire::generation::backbone {

inline constexpr std::size_t bad = std::numeric_limits<std::size_t>::max();

struct node {
  std::size_t id = bad;
  Vec3d pos{};
  SupportKind support = SupportKind::kPole;
  ObjectId pole = kInvalidObjectId;
  ObjectId saved = kInvalidObjectId;
  bool is_new = true;
  bool on_route = false;
  bool pinned = false;
  bool explicit_support = false;
  bool has_tangent = false;
  Vec3d tangent{};
  bool has_source_edge = false;
  ObjectId source_edge_node_a = kInvalidObjectId;
  ObjectId source_edge_node_b = kInvalidObjectId;
  double source_edge_t = 0.0;
  std::vector<SupportNodeBundleMode> bundle_modes{};
};

struct link {
  std::size_t id = bad;
  std::size_t a = bad;
  std::size_t b = bad;
  std::size_t route = 0;
  std::size_t order = bad;
  Vec3d dir{};
  ObjectId saved = kInvalidObjectId;
  bool is_new = true;
  std::size_t arow = bad;
  std::size_t brow = bad;
};

struct graph {
  std::vector<node> nodes{};
  std::vector<link> links{};
};

struct src {
  bool is_open = false;
  std::size_t id = bad;
};

struct pair {
  std::size_t id = bad;
  std::size_t node = bad;
  std::size_t left = bad;
  std::size_t right = bad;
  Vec3d axis{};
};

struct open {
  std::size_t id = bad;
  std::size_t node = bad;
  std::size_t link = bad;
  Vec3d axis{};
};

struct jumper {
  std::size_t node = bad;
  std::size_t row_a = bad;
  std::size_t row_b = bad;
  double interior_angle_deg = 0.0;
  Vec3d node_forward{};
};

struct row {
  std::size_t id = bad;
  std::size_t node = bad;
  src source{};
  Vec3d axis{};
};

struct pairs {
  std::vector<link> links{};
  std::vector<pair> joins{};
  std::vector<open> opens{};
  std::vector<jumper> jumpers{};
  std::vector<row> rows{};
};

struct row_continuity_constraint {
  ObjectId node_id = kInvalidObjectId;
  ObjectId edge_a = kInvalidObjectId;
  std::size_t lane_a = bad;
  ObjectId edge_b = kInvalidObjectId;
  std::size_t lane_b = bad;
};

enum class intent_reason : std::uint8_t {
  none = 0,
  conflicting_rows = 1,
};

struct row_intent {
  std::size_t row = bad;
  std::size_t bundle = bad;
  CurvePassMode pass_mode = CurvePassMode::kPassThrough;
  bool lower_required = false;
  intent_reason reason = intent_reason::none;
  int support_level = 0;
  int support_group_id = -1;
  double endpoint_offset_m = 0.0;
};

struct intent {
  std::vector<row_intent> rows{};
};

struct group_member {
  std::size_t row = bad;
  std::size_t bundle = bad;
};

struct group {
  std::size_t id = bad;
  std::size_t node = bad;
  std::vector<group_member> row_members{};
  Vec3d group_axis{};
  int vertical_order = 0;
  double endpoint_offset_m = 0.0;
  intent_reason reason = intent_reason::none;
};

struct groups {
  std::vector<group> items{};
};

struct trow {
  struct endpoint {
    std::size_t link = bad;
    std::vector<std::vector<ObjectId>> ports{};
  };

  std::size_t row = bad;
  std::size_t node = bad;
  src source{};
  Vec3d axis{};
  ObjectId pole = kInvalidObjectId;
  std::vector<endpoint> endpoints{};
  std::vector<std::vector<int>> placement_band_ids{};
};

struct tspan {
  ObjectId id = kInvalidObjectId;
  std::size_t link = bad;
  std::size_t bundle = bad;
  std::size_t lane = bad;
  std::size_t a_lane = bad;
  std::size_t b_lane = bad;
  std::size_t arow = bad;
  std::size_t brow = bad;
  bool is_new = true;
};

struct topo {
  std::vector<ObjectId> bundles{};
  std::vector<std::size_t> bundle_specs{};
  std::vector<ObjectId> poles{};
  std::vector<ObjectId> new_poles{};
  std::vector<tspan> spans{};
  std::vector<trow> rows{};
};

struct rules {
  SpanLayoutRules data{};
};

struct layout {
  std::vector<SpanLayoutEntry> entries{};
  VisualModelInstanceCache model_instances{};
};

struct curve {
  std::vector<std::pair<ObjectId, DetailCurve>> data{};
};

struct bounds {
  std::vector<std::pair<ObjectId, BoundsCacheEntry>> data{};
};

// The spans and nodes a run rebuilt the visual parts for. A caller that asks
// for it is handed only that share, and puts it into the cache itself.
struct VisualCurvePartScope {
  std::unordered_set<ObjectId> changed_spans{};
  std::unordered_set<ObjectId> affected_nodes{};
  // Of those changed, the ones drawn again only where the edit runs on from them.
  std::unordered_set<ObjectId> met_spans{};
};

struct geom {
  curve curves{};
  bounds boxes{};
  VisualCurvePartCache visual_curves{};
  VisualCurvePartScope visual_scope{};
  bool visual_curves_built = true;
};

struct draw {
  std::vector<std::pair<ObjectId, SpanVisualCacheEntry>> visuals{};
  std::vector<std::pair<ObjectId, SpanRenderCacheEntry>> renders{};
};

class pipeline {
public:
  pipeline(CoreState& state, const BackboneSpec& spec) : state_(state), spec_(spec) {}

  struct build_input {
  private:
    build_input() = default;
    friend class pipeline;

  public:
    graph made{};
    std::vector<std::size_t> active_bundle_indices{};
    std::vector<std::size_t> local_by_input{};
    GenerationTiming* timing = nullptr;
    bool retire_untouched = true;
    std::optional<std::vector<row_continuity_constraint>>
        row_continuity_constraints{};
    ObjectId retired_bundle_id = kInvalidObjectId;
    std::vector<ObjectId> retired_edge_bundle_ids{};
  };

  [[nodiscard]] EditResult<bool> prepare();
  [[nodiscard]] EditResult<bool> check() const;
  [[nodiscard]] build_input build_input_from_spec() const;
  [[nodiscard]] build_input build_input_from_saved_scope(
      graph made, std::vector<std::size_t> active_bundle_indices, bool retire_untouched = true,
      std::optional<std::vector<row_continuity_constraint>>
          row_continuity_constraints = std::nullopt) const;
  [[nodiscard]] build_input build_input_for_bundle_retirement(
      ObjectId bundle_id, std::vector<ObjectId> edge_bundle_ids) const;
  [[nodiscard]] EditResult<GenerateBundleFromPathResult> build(build_input input);
  // Draws every saved line from the ends it was put up at. Nothing is decided
  // again, so a rule for new lines never stands between a save and its world.
  [[nodiscard]] EditResult<bool> draw_saved();

private:
  struct PromotionPlanEntry {
    std::size_t row = bad;
    std::size_t spec_index = bad;
    std::size_t lane_index = bad;
    SavedBackboneRowKey row_key{};
    ObjectId existing_edge_bundle_id = kInvalidObjectId;
    ObjectId existing_bundle_id = kInvalidObjectId;
    std::uint64_t placement_key = 0;
    ObjectId port_id = kInvalidObjectId;
    Vec3d resolved_world_position{};
    bool frame_resolved = false;
  };

  struct endpoint_facts {
    ObjectId endpoint_node = kInvalidObjectId;
    ObjectId pole = kInvalidObjectId;
    ObjectId port = kInvalidObjectId;
    SourceEdgeProjectionRef projection{};
    int support_group_id = -1;
    double endpoint_offset_m = 0.0;
    Vec3d row_axis{};
  };

  struct route {
    bool active = false;
    ChangeSet change_set{};
    pairs ps{};
    groups placement{};
    topo made{};
    std::vector<ObjectId> scope_edge_bundle_ids{};
    std::vector<ObjectId> touched_span_ids{};
    std::vector<ObjectId> touched_port_ids{};
    std::vector<ObjectId> retired_pole_ids{};
    ObjectId retired_bundle_id = kInvalidObjectId;
    std::vector<ObjectId> retired_edge_bundle_ids{};
  };

  [[nodiscard]] EditResult<route> emit_route(GenerationTiming*);
  [[nodiscard]] EditResult<bool> save_derived(const route&, GenerationTiming*);
  [[nodiscard]] EditResult<bool> check_bundle_retirement(const route&) const;
  void retire_untouched(route* made);
  [[nodiscard]] EditResult<pairs> make(const graph& made) const;
  [[nodiscard]] EditResult<intent> make(const pairs& ps) const;
  [[nodiscard]] EditResult<groups> make(const pairs& ps, const intent& intents) const;
  [[nodiscard]] EditResult<bool> check(const pairs& ps) const;
  [[nodiscard]] EditResult<std::vector<PromotionPlanEntry>> plan_promotions(const pairs& ps) const;
  [[nodiscard]] EditResult<topo> emit(const pairs& ps, const groups& placement);
  [[nodiscard]] EditResult<bool> emit_poles(topo* made, const pairs& ps, ChangeSet* changes);
  [[nodiscard]] EditResult<bool> emit_bundles(topo* made, ChangeSet* changes);
  [[nodiscard]] EditResult<bool> emit_ports(topo* made, const pairs& ps,
                                            const groups& placement, ChangeSet* changes);
  [[nodiscard]] EditResult<bool> emit_spans(topo* made, const pairs& ps, ChangeSet* changes);
  [[nodiscard]] SpanLayoutRule layout_rule(ObjectId span_id, const endpoint_facts& start,
                                           const endpoint_facts& end) const;
  [[nodiscard]] rules make(const topo& made, const pairs& ps, const groups& placement) const;
  [[nodiscard]] EditResult<layout> make(const rules& made,
                                       const std::unordered_set<ObjectId>& pole_scope) const;
  [[nodiscard]] EditResult<geom> make(const layout& made) const;
  [[nodiscard]] draw make(const layout& placed, const geom& shaped) const;
  void save(const rules& made);
  void save(layout made);
  void save(geom made);
  void save(draw made);
  [[nodiscard]] EditResult<bool> save_graph(const topo& made, const pairs& ps,
                                            const groups& placement,
                                            ChangeSet* changes);
  [[nodiscard]] std::size_t local(std::size_t input_point) const;
  // Whether this build draws the line over the link.
  [[nodiscard]] bool draws(const link& edge, const BackboneBundleSpec& spec) const;
  [[nodiscard]] bool runs(const link& edge, const BackboneBundleSpec& spec) const;
  [[nodiscard]] bool outnumbers_source(const link& edge, const node& at, const BackboneBundleSpec& spec) const;
  [[nodiscard]] std::string blocked(const link& edge, const BackboneBundleSpec& spec) const;

  CoreState& state_;
  const BackboneSpec& spec_;
  graph g_{};
  std::vector<std::size_t> active_bundle_indices_{};
  std::vector<std::size_t> local_by_input_{};
  std::vector<ObjectId> saved_node_by_input_{};
  std::vector<PromotionPlanEntry> promotion_plan_{};
  bool with_visual_curves_ = true;
  std::optional<std::vector<row_continuity_constraint>>
      row_continuity_input_{};
};

} // namespace city::wire::generation::backbone
