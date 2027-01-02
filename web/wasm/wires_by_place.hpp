#pragma once

#include "by_square.hpp"

#include "city/roadside/roadside.hpp"
#include "city/wire/core_authoritative_types.hpp"

#include <array>
#include <cstdint>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace city::web {

// The supports and the lines between them, found by place. Follows the saved
// lines by what changed since it last read them.
class WiresByPlace {
public:
  using Id = wire::ObjectId;
  struct Support {
    Id pole = 0;
    roadside::Point at{};
  };
  struct Line {
    Id a = 0;
    Id b = 0;
    std::vector<Id> bundles{};
  };

  void Follow(const wire::SavedBackboneGraph& now) {
    std::unordered_set<Id> supports{};
    std::unordered_set<Id> lines{};
    const auto parted = [&](const wire::SavedBackboneEdge& edge) {
      for (const Id end : {edge.node_a, edge.node_b}) {
        std::erase(hangs_[end], edge.edge_id);
        supports.insert(end);
      }
    };
    // A row can move to another page, so all that left is taken out first.
    read_.nodes.for_each_changed(now.nodes, [&](const auto& node) {
      supports_.erase(node.node_id);
      supports.insert(node.node_id);
    });
    read_.edges.for_each_changed(now.edges, [&](const auto& edge) {
      parted(edge);
      if (const auto line = lines_.find(edge.edge_id); line != lines_.end()) line->second.a = line->second.b = 0;
      lines.insert(edge.edge_id);
    });
    read_.edge_bundles.for_each_changed(now.edge_bundles, [&](const auto& item) {
      if (const auto line = lines_.find(item.edge_id); line != lines_.end()) std::erase(line->second.bundles, item.bundle_id);
      lines.insert(item.edge_id);
    });
    now.nodes.for_each_changed(read_.nodes, [&](const auto& node) {
      supports_[node.node_id] = {node.pole_id, {node.position.x, node.position.y, node.position.z}};
      supports.insert(node.node_id);
    });
    now.edges.for_each_changed(read_.edges, [&](const auto& edge) {
      Line& line = lines_[edge.edge_id];
      line.a = edge.node_a;
      line.b = edge.node_b;
      for (const Id end : {edge.node_a, edge.node_b}) {
        hangs_[end].push_back(edge.edge_id);
        supports.insert(end);
      }
      lines.insert(edge.edge_id);
    });
    now.edge_bundles.for_each_changed(read_.edge_bundles, [&](const auto& item) {
      lines_[item.edge_id].bundles.push_back(item.bundle_id);
      lines.insert(item.edge_id);
    });
    read_ = now;

    for (const Id id : supports)
      if (const auto held = hangs_.find(id); held != hangs_.end()) lines.insert(held->second.begin(), held->second.end());
    for (const Id id : lines) {
      const auto line = lines_.find(id);
      if (line == lines_.end()) continue;
      for (const Id end : {line->second.a, line->second.b}) supports.insert(end);
      if (strung(line->second)) near_lines_.Put(id, box_of(std::array{supports_.at(line->second.a).at, supports_.at(line->second.b).at}));
      else near_lines_.Take(id);
      if (line->second.a == 0 && line->second.bundles.empty()) lines_.erase(line);
    }
    for (const Id id : supports) {
      const auto support = supports_.find(id);
      if (support == supports_.end() || LinesAt(id).empty()) near_supports_.Take(id);
      else near_supports_.Put(id, box_of(std::array{support->second.at}));
      if (const auto held = hangs_.find(id); held != hangs_.end() && held->second.empty()) hangs_.erase(held);
    }
  }

  // Those that hold a line, in the order of their ids.
  [[nodiscard]] std::vector<Id> SupportsNear(const Box& box) const { return near_supports_.Near(box); }
  [[nodiscard]] std::vector<const Line*> LinesNear(const Box& box) const {
    std::vector<const Line*> found{};
    for (const Id id : near_lines_.Near(box)) found.push_back(&lines_.at(id));
    std::ranges::sort(found, {}, [](const Line* line) { return std::tuple{line->a, line->b}; });
    return found;
  }
  [[nodiscard]] std::vector<const Line*> LinesAt(Id support) const {
    std::vector<const Line*> found{};
    if (const auto held = hangs_.find(support); held != hangs_.end())
      for (const Id id : held->second)
        if (const Line& line = lines_.at(id); strung(line)) found.push_back(&line);
    return found;
  }
  [[nodiscard]] const Support& support(Id id) const { return supports_.at(id); }
  [[nodiscard]] bool AnyLine(const auto& wanted) const {
    return std::ranges::any_of(lines_, [&](const auto& line) { return strung(line.second) && wanted(line.second); });
  }

private:
  [[nodiscard]] bool strung(const Line& line) const {
    return line.a != line.b && !line.bundles.empty() && supports_.contains(line.a) && supports_.contains(line.b);
  }

  wire::SavedBackboneGraph read_{};
  std::unordered_map<Id, Support> supports_{};
  std::unordered_map<Id, Line> lines_{};
  std::unordered_map<Id, std::vector<Id>> hangs_{};
  BySquare near_supports_{};
  BySquare near_lines_{};
};

} // namespace city::web
