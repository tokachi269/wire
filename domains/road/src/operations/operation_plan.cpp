#include "operation_plan.hpp"

#include <string>
#include <string_view>

namespace city::road::operations {
namespace {

template <typename Rows>
Result<bool> add_rows(Rows& rows, const std::vector<typename Rows::value_type>& additions,
                      std::string_view label) {
  for (const auto& addition : additions) {
    if (!rows.insert(addition))
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, std::string(label) + " add id already exists");
  }
  return Result<bool>::Ok(true);
}

template <typename Rows>
Result<bool> replace_rows(Rows& rows, const std::vector<typename Rows::value_type>& replacements,
                          std::string_view label) {
  for (const auto& replacement : replacements) {
    if (!rows.replace(replacement))
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, std::string(label) + " replacement id is missing");
  }
  return Result<bool>::Ok(true);
}

template <typename Rows>
Result<bool> remove_rows(Rows& rows, const std::vector<typename Rows::Key>& removals, std::string_view label) {
  for (const auto& removal : removals) {
    if (!rows.erase(removal))
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, std::string(label) + " removal id is missing");
  }
  return Result<bool>::Ok(true);
}

} // namespace

Result<bool> Apply(const OperationPlan& plan, SavedRoadGraph& authoritative, std::uint64_t& next_id) {
  Result<bool> result = Result<bool>::Ok(true);
  result = remove_rows(authoritative.manual_lines, plan.remove_manual_lines, "manual line");
  if (!result.ok) return result;
  result = remove_rows(authoritative.manual_areas, plan.remove_manual_areas, "manual area");
  if (!result.ok) return result;
  result = remove_rows(authoritative.side_overrides, plan.remove_side_overrides, "side override");
  if (!result.ok) return result;
  result = remove_rows(authoritative.areas, plan.remove_areas, "area");
  if (!result.ok) return result;
  result = remove_rows(authoritative.connection_policy_overrides, plan.remove_connection_policy_overrides, "connection policy override");
  if (!result.ok) return result;
  result = remove_rows(authoritative.approach_geometry_overrides, plan.remove_approach_geometry_overrides, "approach geometry override");
  if (!result.ok) return result;
  result = remove_rows(authoritative.auto_marking_overrides, plan.remove_auto_marking_overrides, "auto marking override");
  if (!result.ok) return result;
  result = remove_rows(authoritative.junction_marking_overrides, plan.remove_junction_marking_overrides, "junction marking override");
  if (!result.ok) return result;
  result = remove_rows(authoritative.transitions, plan.remove_transitions, "transition");
  if (!result.ok) return result;
  result = remove_rows(authoritative.lane_connections, plan.remove_lane_connections, "lane connection");
  if (!result.ok) return result;
  result = remove_rows(authoritative.boundary_continuations, plan.remove_boundary_continuations, "boundary continuation");
  if (!result.ok) return result;
  result = remove_rows(authoritative.segments, plan.remove_segments, "segment");
  if (!result.ok) return result;
  result = remove_rows(authoritative.corridors, plan.remove_corridors, "corridor");
  if (!result.ok) return result;
  result = remove_rows(authoritative.nodes, plan.remove_nodes, "node");
  if (!result.ok) return result;
  result = replace_rows(authoritative.nodes, plan.replace_nodes, "node");
  if (!result.ok) return result;
  result = replace_rows(authoritative.segments, plan.replace_segments, "segment");
  if (!result.ok) return result;
  result = replace_rows(authoritative.corridors, plan.replace_corridors, "corridor");
  if (!result.ok) return result;
  result = replace_rows(authoritative.areas, plan.replace_areas, "area");
  if (!result.ok) return result;
  result = replace_rows(authoritative.layout_templates, plan.replace_layout_templates, "section");
  if (!result.ok) return result;
  result = add_rows(authoritative.nodes, plan.add_nodes, "node");
  if (!result.ok) return result;
  result = add_rows(authoritative.segments, plan.add_segments, "segment");
  if (!result.ok) return result;
  result = add_rows(authoritative.corridors, plan.add_corridors, "corridor");
  if (!result.ok) return result;
  result = add_rows(authoritative.layout_templates, plan.add_layout_templates, "section");
  if (!result.ok) return result;
  result = add_rows(authoritative.structures, plan.add_structures, "structure");
  if (!result.ok) return result;
  result = add_rows(authoritative.transitions, plan.add_transitions, "transition");
  if (!result.ok) return result;
  result = add_rows(authoritative.lane_connections, plan.add_lane_connections, "lane connection");
  if (!result.ok) return result;
  result = add_rows(authoritative.boundary_continuations, plan.add_boundary_continuations, "boundary continuation");
  if (!result.ok) return result;
  result = add_rows(authoritative.connection_policy_overrides, plan.add_connection_policy_overrides, "connection policy override");
  if (!result.ok) return result;
  result = add_rows(authoritative.approach_geometry_overrides, plan.add_approach_geometry_overrides, "approach geometry override");
  if (!result.ok) return result;
  result = add_rows(authoritative.auto_marking_overrides, plan.add_auto_marking_overrides, "auto marking override");
  if (!result.ok) return result;
  result = add_rows(authoritative.junction_marking_overrides, plan.add_junction_marking_overrides, "junction marking override");
  if (!result.ok) return result;
  result = add_rows(authoritative.manual_lines, plan.add_manual_lines, "manual line");
  if (!result.ok) return result;
  result = add_rows(authoritative.manual_areas, plan.add_manual_areas, "manual area");
  if (!result.ok) return result;
  result = add_rows(authoritative.side_overrides, plan.add_side_overrides, "side override");
  if (!result.ok) return result;
  result = add_rows(authoritative.areas, plan.add_areas, "area");
  if (!result.ok) return result;

  next_id = plan.next_id_after;
  return Result<bool>::Ok(true);
}

} // namespace city::road::operations
