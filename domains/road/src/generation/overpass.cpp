#include "overpass.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <utility>

#include "../geometry/geometry.hpp"
#include "vertical.hpp"

namespace city::road::generation {
namespace {

using internal::cross;
using internal::flat;
using internal::subtract;

constexpr double kCellM = 64.0;
constexpr double kStepM = 1.0;
// Of the spacing, how far a column may move along the road.
constexpr double kMostShift = 0.45;

using Triangle = std::array<Vec3d, 3>;

struct Box {
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();

  template <typename Points> static Box around(const Points &points) {
    Box box{};
    for (const auto &point : points) {
      box.min_x = std::min(box.min_x, point.x);
      box.min_y = std::min(box.min_y, point.y);
      box.max_x = std::max(box.max_x, point.x);
      box.max_y = std::max(box.max_y, point.y);
    }
    return box;
  }
  [[nodiscard]] Box grown(double by) const {
    return {min_x - by, min_y - by, max_x + by, max_y + by};
  }
  [[nodiscard]] bool meets(const Box &other) const {
    return min_x <= other.max_x && other.min_x <= max_x &&
           min_y <= other.max_y && other.min_y <= max_y;
  }
};

using Cell = std::pair<int, int>;

void add_cells(const Box &box, std::set<Cell> &cells) {
  const auto at = [](double value) {
    return static_cast<int>(std::floor(value / kCellM));
  };
  for (int x = at(box.min_x); x <= at(box.max_x); ++x)
    for (int y = at(box.min_y); y <= at(box.max_y); ++y)
      cells.insert({x, y});
}

std::set<Cell> cells_of(const RoadFootprint &outline, double grown_by) {
  std::set<Cell> cells{};
  for (const auto &piece : outline.pieces)
    add_cells(Box::around(piece).grown(grown_by), cells);
  return cells;
}

std::set<PartOwner> owners_in(const RoadParts &parts, const std::set<Cell> &cells) {
  std::set<PartOwner> owners{};
  for (const Cell &cell : cells) {
    for (auto row = parts.laid_in.lower_bound({cell, {PartOwner::Kind::kSegment, 0}});
         row != parts.laid_in.end() && row->cell == cell; ++row)
      owners.insert(row->owner);
  }
  return owners;
}

// One part of the road as it lies over or under another.
struct Layer {
  PartOwner owner{};
  std::vector<RoadNodeId> nodes{};
  const RoadStructure *structure = nullptr;
  const std::vector<Mesh> *surface = nullptr;
  const StructureOutput *made = nullptr;
  const RoadFootprint *outline = nullptr;
  const DerivedSegment *segment = nullptr;

  [[nodiscard]] bool raised() const {
    return structure != nullptr && structure->kind == StructureKind::kElevated;
  }
  [[nodiscard]] bool joins(const Layer &other) const {
    return std::ranges::find_first_of(nodes, other.nodes) != nodes.end();
  }
};

Layer layer_of(const SavedRoadGraph &graph, const RoadParts &parts,
               PartOwner owner) {
  Layer layer{};
  layer.owner = owner;
  if (owner.kind == PartOwner::Kind::kSegment) {
    const SegmentPart &part = *parts.segments.find(owner.id)->part;
    const RoadSegment &segment = *graph.segments.find(owner.id);
    layer.nodes = {segment.node_a, segment.node_b};
    layer.structure = graph.structures.find(segment.structure);
    layer.surface = &part.surface.surface_meshes;
    layer.made = &part.structure;
    layer.outline = &part.outline.footprint;
    layer.segment = &part.segment;
  } else {
    const ConnectionPart &part = *parts.connections.find(owner.id)->part;
    layer.nodes = {owner.id};
    layer.structure = graph.structures.find(part.connection.structure);
    layer.surface = &part.meshes;
    layer.made = &part.structure;
    layer.outline = &part.outline.footprint;
  }
  return layer;
}

void add_faces(const Layer &layer, bool traffic_only, const Box &within,
               std::vector<Triangle> &faces) {
  for (const Mesh &mesh : *layer.surface) {
    if (traffic_only &&
        !(mesh.style == RenderStyleFromSurface(builtin_surface_styles::kAsphalt)))
      continue;
    for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
      const Triangle face{mesh.vertices[mesh.indices[index]],
                          mesh.vertices[mesh.indices[index + 1]],
                          mesh.vertices[mesh.indices[index + 2]]};
      if (Box::around(face).meets(within))
        faces.push_back(face);
    }
  }
}

double distance_to(const Triangle &face, Vec2d point) {
  double least_m = std::numeric_limits<double>::infinity();
  int left = 0;
  int right = 0;
  for (std::size_t index = 0; index < 3; ++index) {
    const Vec2d from = flat(face[index]);
    const Vec2d along = subtract(flat(face[(index + 1) % 3]), from);
    const Vec2d to = subtract(point, from);
    const double length2 = internal::dot(along, along);
    const double t =
        length2 <= 0.0 ? 0.0 : std::clamp(internal::dot(to, along) / length2, 0.0, 1.0);
    least_m = std::min(
        least_m, internal::magnitude(subtract(to, internal::scale(along, t))));
    (cross(along, to) >= 0.0 ? left : right) += 1;
  }
  return left == 3 || right == 3 ? 0.0 : least_m;
}

double height_on(const Triangle &face, Vec2d point) {
  const Vec2d a = subtract(flat(face[1]), flat(face[0]));
  const Vec2d b = subtract(flat(face[2]), flat(face[0]));
  const Vec2d to = subtract(point, flat(face[0]));
  const double twice = cross(a, b);
  return face[0].z + (face[1].z - face[0].z) * cross(to, b) / twice +
         (face[2].z - face[0].z) * cross(a, to) / twice;
}

// What two faces cover together, seen from above.
std::vector<Vec2d> shared_area(const Triangle &first, Triangle second) {
  std::vector<Vec2d> area{flat(first[0]), flat(first[1]), flat(first[2])};
  if (cross(subtract(flat(second[1]), flat(second[0])),
            subtract(flat(second[2]), flat(second[0]))) < 0.0)
    std::swap(second[1], second[2]);
  for (std::size_t index = 0; index < 3 && !area.empty(); ++index) {
    const Vec2d from = flat(second[index]);
    const Vec2d along = subtract(flat(second[(index + 1) % 3]), from);
    std::vector<Vec2d> kept{};
    for (std::size_t at = 0; at < area.size(); ++at) {
      const Vec2d &here = area[at];
      const Vec2d &next = area[(at + 1) % area.size()];
      const double here_in = cross(along, subtract(here, from));
      const double next_in = cross(along, subtract(next, from));
      if (here_in >= 0.0)
        kept.push_back(here);
      if ((here_in < 0.0) != (next_in < 0.0))
        kept.push_back(internal::add(
            here, internal::scale(subtract(next, here), here_in / (here_in - next_in))));
    }
    area = std::move(kept);
  }
  return area;
}

bool is_flat(const Triangle &face) {
  return std::abs(cross(subtract(flat(face[1]), flat(face[0])),
                        subtract(flat(face[2]), flat(face[0])))) > 1e-6;
}

// The tightest place under one part and above another, where it is too low.
std::optional<DerivedHeadroom> headroom_between(const Layer &above,
                                                const Layer &below) {
  Box whole{};
  for (const Triangle &face : above.made->ceilings) {
    const Box box = Box::around(face);
    whole = {std::min(whole.min_x, box.min_x), std::min(whole.min_y, box.min_y),
             std::max(whole.max_x, box.max_x), std::max(whole.max_y, box.max_y)};
  }
  std::vector<Triangle> traffic{};
  add_faces(below, true, whole, traffic);
  std::erase_if(traffic, [](const Triangle &face) { return !is_flat(face); });
  if (traffic.empty())
    return std::nullopt;
  const double depth_m = std::abs(above.structure->contour.back().height_m);
  DerivedHeadroom tightest{above.owner, below.owner, {}, above.structure->headroom_below_m,
                           above.structure->headroom_below_m};
  bool found = false;
  for (const Triangle &under : above.made->ceilings) {
    if (!is_flat(under))
      continue;
    const Box box = Box::around(under);
    for (const Triangle &face : traffic) {
      if (!Box::around(face).meets(box))
        continue;
      for (const Vec2d &point : shared_area(under, face)) {
        const double road_m = height_on(face, point);
        const double clear_m = height_on(under, point) + kGroundBelowM - road_m;
        // Higher than the deck itself, it is the other road that is above.
        if (clear_m <= -depth_m || clear_m >= tightest.clear_m)
          continue;
        found = true;
        tightest.clear_m = clear_m;
        tightest.at = {point.x, point.y, road_m};
      }
    }
  }
  return found ? std::optional(tightest) : std::nullopt;
}

struct Deck {
  Vec3d position{};
  Vec2d left{};
  // Of its edges, from the alignment.
  double left_m = 0.0;
  double right_m = 0.0;
};

Result<Deck> deck_at(const Layer &layer, double distance_m) {
  const DerivedSegment &segment = *layer.segment;
  const Result<RoadFrame> frame = road_frame_at(segment, distance_m);
  if (!frame.ok)
    return Result<Deck>::Fail(frame.failure_category, frame.error);
  const std::vector<double> &rows = segment.surface_segment_distances_m;
  const auto next = std::ranges::upper_bound(rows, distance_m);
  const std::size_t after = std::clamp<std::size_t>(
      static_cast<std::size_t>(next - rows.begin()), 1, rows.size() - 1);
  const SectionEvaluation *first = FindSectionAt(segment, rows[after - 1]);
  const SectionEvaluation *second = FindSectionAt(segment, rows[after]);
  if (first == nullptr || second == nullptr)
    return Result<Deck>::Fail(CommitFailureCategory::kInternalError,
                              "road pier sample is missing");
  const double t = std::clamp((distance_m - rows[after - 1]) /
                                  (rows[after] - rows[after - 1]),
                              0.0, 1.0);
  Deck deck{};
  deck.right_m = std::lerp(first->boundaries.front().lateral_m,
                           second->boundaries.front().lateral_m, t);
  deck.left_m = std::lerp(first->boundaries.back().lateral_m,
                          second->boundaries.back().lateral_m, t);
  deck.left = internal::normalize(flat(frame.value.lateral));
  deck.position = place_on_frame(frame.value, 0.5 * (deck.left_m + deck.right_m), 0.0);
  deck.position.z += layer.structure->contour.back().height_m;
  return Result<Deck>::Ok(deck);
}

Result<std::vector<DerivedPier>> stand_piers(const Layer &layer,
                                             const std::vector<Layer> &below) {
  using Out = Result<std::vector<DerivedPier>>;
  const PierRule &rule = layer.structure->piers;
  std::vector<DerivedPier> piers{};
  const DerivedSegment &segment = *layer.segment;
  if (rule.spacing_m <= 0.0 || segment.surface_segment_distances_m.size() < 2)
    return Out::Ok({});
  const int count =
      std::max(1, static_cast<int>(std::lround(segment.length_m / rule.spacing_m)));
  const double spacing_m = segment.length_m / count;
  const double needed_m = 0.5 * rule.column_width_m + rule.clear_m;
  for (int index = 0; index < count; ++index) {
    const double middle_m = (index + 0.5) * spacing_m;
    if (middle_m < segment.surface_start_m || middle_m > segment.surface_end_m)
      continue;
    const Result<Deck> middle = deck_at(layer, middle_m);
    if (!middle.ok)
      return Out::Fail(middle.failure_category, middle.error);
    const double half_m = 0.5 * (middle.value.left_m - middle.value.right_m);
    const Box within = Box::around(std::array{middle.value.position})
                           .grown(spacing_m * 0.5 + half_m + rule.reach_m + needed_m);
    std::vector<Triangle> taken{};
    for (const Layer &other : below) {
      const bool ground =
          other.structure == nullptr && other.owner.kind == PartOwner::Kind::kSegment;
      add_faces(other, ground, within, taken);
    }
    const auto stands = [&](const Deck &deck, double lateral_m) {
      const Vec2d at =
          internal::add(flat(deck.position), internal::scale(deck.left, lateral_m));
      return std::ranges::none_of(taken, [&](const Triangle &face) {
        return std::min({face[0].z, face[1].z, face[2].z}) < deck.position.z &&
               distance_to(face, at) < needed_m;
      });
    };
    std::vector<std::pair<double, Deck>> places{{middle_m, middle.value}};
    for (double off_m = kStepM; off_m <= kMostShift * spacing_m; off_m += kStepM) {
      for (const double distance_m : {middle_m + off_m, middle_m - off_m}) {
        if (distance_m < segment.surface_start_m || distance_m > segment.surface_end_m)
          continue;
        const Result<Deck> deck = deck_at(layer, distance_m);
        if (!deck.ok)
          return Out::Fail(deck.failure_category, deck.error);
        places.emplace_back(distance_m, deck.value);
      }
    }
    const auto columns_at = [&](const Deck &deck) -> std::vector<double> {
      std::vector<double> columns{};
      const double edge_m = 0.5 * (deck.left_m - deck.right_m);
      for (const double side : {-1.0, 1.0}) {
        for (double out_m = 0.5 * rule.column_width_m; out_m <= rule.reach_m; out_m += 0.5) {
          if (!stands(deck, side * (edge_m + out_m)))
            continue;
          columns.push_back(side * (edge_m + out_m));
          break;
        }
      }
      return columns.size() == 2 ? columns : std::vector<double>{};
    };
    std::vector<double> columns{};
    auto chosen = std::ranges::find_if(places, [&](const auto &place) {
      return stands(place.second, 0.0);
    });
    if (chosen != places.end()) {
      columns = {0.0};
    } else {
      chosen = std::ranges::find_if(places, [&](const auto &place) {
        columns = columns_at(place.second);
        return !columns.empty();
      });
    }
    const auto &[distance_m, deck] = chosen == places.end() ? places.front() : *chosen;
    piers.push_back(DerivedPier{layer.owner.id, distance_m, deck.position, deck.left,
                                deck.left_m - deck.right_m, rule.column_width_m,
                                layer.structure->style_id, std::move(columns)});
  }
  return Out::Ok(std::move(piers));
}

} // namespace

std::vector<RoadSegmentId> segments_beside(const SavedRoadGraph &graph,
                                           const RoadParts &parts, const Path &path) {
  const std::vector<Vec2d> points = FlattenPath(path);
  std::set<Cell> cells{};
  for (std::size_t index = 0; index + 1 < points.size(); ++index) {
    const Vec2d along = subtract(points[index + 1], points[index]);
    const int count = 1 + static_cast<int>(internal::magnitude(along) / kCellM);
    for (int part = 0; part < count; ++part) {
      const auto at = [&](int step) {
        return internal::add(points[index], internal::scale(along, static_cast<double>(step) / count));
      };
      add_cells(Box::around(std::array{at(part), at(part + 1)}), cells);
    }
  }
  std::set<RoadSegmentId> found{};
  for (const PartOwner &owner : owners_in(parts, cells)) {
    if (owner.kind == PartOwner::Kind::kSegment) {
      found.insert(owner.id);
      continue;
    }
    // The centre lines go on to the node under the surface of the connection.
    for (const RoadSegment *segment : graph.segments.referring(owner.id))
      found.insert(segment->id);
  }
  return {found.begin(), found.end()};
}

Result<bool> update_overpasses(const SavedRoadGraph &graph,
                               const RoadParts &before, RoadParts &parts,
                               DerivedRoad &derived) {
  std::set<Cell> changed{};
  std::vector<LaidIn> entered{};
  std::set<PartOwner> raised{};
  const auto look_at = [&](PartOwner::Kind kind) {
    return [&, kind](const auto *old, const auto *now) {
      if (old != nullptr) {
        const PartOwner owner{kind, old->id};
        for (const Cell &cell : cells_of(old->part->outline.footprint, 0.0)) {
          parts.laid_in.erase({cell, owner});
          changed.insert(cell);
        }
        derived.piers.erase(owner);
        derived.headrooms.erase(owner);
      }
      if (now != nullptr) {
        for (const Cell &cell : cells_of(now->part->outline.footprint, 0.0)) {
          entered.push_back({cell, {kind, now->id}});
          changed.insert(cell);
        }
      }
    };
  };
  parts.segments.for_each_change(before.segments, look_at(PartOwner::Kind::kSegment));
  parts.connections.for_each_change(before.connections,
                                    look_at(PartOwner::Kind::kConnection));
  std::ranges::sort(entered);
  for (const LaidIn &row : entered)
    parts.laid_in.insert(row);

  // A column may stand beside its road, in the next cell.
  std::set<Cell> near = changed;
  for (const auto &[x, y] : changed)
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        near.insert({x + dx, y + dy});
  for (const PartOwner &owner : owners_in(parts, near)) {
    const Layer layer = layer_of(graph, parts, owner);
    if (!layer.raised())
      continue;
    const double beside_m =
        layer.structure->piers.reach_m + layer.structure->piers.column_width_m;
    std::vector<Layer> others{};
    for (const PartOwner &other : owners_in(parts, cells_of(*layer.outline, beside_m))) {
      if (other == owner)
        continue;
      Layer found = layer_of(graph, parts, other);
      const bool buried = found.structure != nullptr &&
                          found.structure->kind == StructureKind::kTunnel;
      if (!buried && !found.joins(layer))
        others.push_back(std::move(found));
    }
    std::vector<DerivedHeadroom> tight{};
    for (const Layer &other : others) {
      if (const auto headroom = headroom_between(layer, other))
        tight.push_back(*headroom);
    }
    derived.headrooms.put(owner, std::move(tight));
    if (layer.segment == nullptr)
      continue;
    Result<std::vector<DerivedPier>> piers = stand_piers(layer, others);
    if (!piers.ok)
      return Result<bool>::Fail(piers.failure_category, piers.error);
    derived.piers.put(owner, std::move(piers.value));
  }
  return Result<bool>::Ok(true);
}

} // namespace city::road::generation
