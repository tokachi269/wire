#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <ranges>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <unordered_map>
#include <vector>

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include "city/wire/visual_delta.hpp"
#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/model_descriptor.hpp"
#include "city/wire/service_lines.hpp"
#include "city/wire/stay_wires.hpp"
#include "city/road/road.hpp"
#include "city/road/run_shape.hpp"
#include "city/road/street_plan.hpp"
#include "city/roadside/roadside.hpp"
#include "city/terrain/earthwork.hpp"
#include "city/wire/coord_utils.hpp"
#include "pole_surroundings.hpp"
#include "kerb_step.hpp"
#include "roads_by_place.hpp"
#include "wires_by_place.hpp"
#include "sign_places.hpp"

namespace {

using emscripten::val;
using city::wire::BackboneBundleSpec;
using city::wire::BackboneInputSpec;
using city::wire::BackboneSpec;
using city::wire::BundleKind;
using city::wire::BundleTemplateId;
using city::wire::CoreState;
using city::wire::CoreView;
using city::wire::CommitFailureCategory;
using city::wire::GenerationTiming;
using city::wire::ObjectId;
using city::wire::PickHitKind;
using city::wire::PickResult;
using city::wire::PoleTypeId;
using city::wire::ResolveBranchPickOptions;
using city::wire::SpanLayer;
using city::wire::SupportKind;
using city::wire::Vec3d;

constexpr std::array<std::string_view, 3> road_area_bay_keys{"parallel", "angled", "sawtooth"};

[[nodiscard]] val road_result_value(bool ok,
                                    const std::string& error,
                                    city::road::CommitFailureCategory failure_category = city::road::CommitFailureCategory::kNone,
                                    const std::string& reason_code = {}) {
  val result = val::object();
  result.set("ok", ok);
  result.set("error", error);
  result.set("failureCategory", static_cast<int>(failure_category));
  result.set("reasonCode", ok ? std::string{} :
      (reason_code.empty() ? city::road::DefaultReasonCode(failure_category) : reason_code));
  return result;
}

[[nodiscard]] std::string road_material_key(city::road::RenderStyleRef style) {
  if (style.domain == city::road::RenderStyleDomain::kSurface) {
    if (style.value == city::road::builtin_surface_styles::kAsphalt.value) return "asphalt";
    if (style.value == city::road::builtin_surface_styles::kSidewalk.value) return "sidewalk";
    if (style.value == city::road::builtin_surface_styles::kCurb.value) return "curb";
    if (style.value == city::road::builtin_surface_styles::kMedian.value) return "median";
    if (style.value == city::road::builtin_surface_styles::kConcrete.value) return "concrete";
  }
  if (style.domain == city::road::RenderStyleDomain::kMarking) {
    if (style.value == city::road::builtin_marking_styles::kWhiteSolid.value) return "road_marking";
    if (style.value == city::road::builtin_marking_styles::kCenterLine.value) return "road_marking_center";
    if (style.value == city::road::builtin_marking_styles::kStopLine.value) return "road_marking_stop";
    if (style.value == city::road::builtin_marking_styles::kCrosswalk.value) return "road_marking_crosswalk";
    if (style.value == city::road::builtin_marking_styles::kWhiteDashed.value) return "road_marking_dashed";
  }
  throw std::runtime_error("unknown road render style id");
}

[[nodiscard]] std::string road_structure_key(const city::road::RoadStructure* structure) {
  if (structure == nullptr) return "ground";
  switch (structure->kind) {
    case city::road::StructureKind::kElevated: return "elevated";
    case city::road::StructureKind::kCutting: return "cutting";
    case city::road::StructureKind::kTunnel: return "tunnel";
  }
  return "ground";
}

[[nodiscard]] std::optional<city::road::StructureKind> road_structure_kind(const std::string& key) {
  if (key == "elevated") return city::road::StructureKind::kElevated;
  if (key == "cutting") return city::road::StructureKind::kCutting;
  if (key == "tunnel") return city::road::StructureKind::kTunnel;
  return std::nullopt;
}

[[nodiscard]] std::string road_uv_mapping_key(city::road::MeshUvMapping mapping) {
  switch (mapping) {
    case city::road::MeshUvMapping::kWorld:
      return "world";
    case city::road::MeshUvMapping::kAlongProfile:
      return "along_profile";
  }
  return "world";
}

// The catalogue of road cross sections lives in web/src/road_templates.ts. It
// names Core's built-in surface and marking styles by key; the numbers stay
// here so the adapter never invents a style.
[[nodiscard]] std::optional<city::road::SurfaceStyleId> road_surface_style_id(
    const std::string& key) {
  if (key == "asphalt") return city::road::builtin_surface_styles::kAsphalt;
  if (key == "sidewalk") return city::road::builtin_surface_styles::kSidewalk;
  if (key == "curb") return city::road::builtin_surface_styles::kCurb;
  if (key == "median") return city::road::builtin_surface_styles::kMedian;
  if (key == "concrete") return city::road::builtin_surface_styles::kConcrete;
  return std::nullopt;
}

[[nodiscard]] std::optional<city::road::MarkingStyleId> road_marking_style_id(
    const std::string& key) {
  if (key == "white_solid") return city::road::builtin_marking_styles::kWhiteSolid;
  if (key == "white_dashed") return city::road::builtin_marking_styles::kWhiteDashed;
  if (key == "center_line") return city::road::builtin_marking_styles::kCenterLine;
  if (key == "stop_line") return city::road::builtin_marking_styles::kStopLine;
  if (key == "crosswalk") return city::road::builtin_marking_styles::kCrosswalk;
  return std::nullopt;
}

[[nodiscard]] std::optional<city::road::StripFunction> road_strip_function(
    const std::string& key) {
  if (key == "sidewalk") return city::road::StripFunction::kSidewalk;
  if (key == "shoulder") return city::road::StripFunction::kShoulder;
  if (key == "carriageway") return city::road::StripFunction::kCarriageway;
  if (key == "median") return city::road::StripFunction::kMedian;
  return std::nullopt;
}

[[nodiscard]] std::optional<city::road::RoadClass> road_class_value(
    const std::string& key) {
  if (key == "local") return city::road::RoadClass::kLocal;
  if (key == "collector") return city::road::RoadClass::kCollector;
  if (key == "arterial") return city::road::RoadClass::kArterial;
  if (key == "ramp") return city::road::RoadClass::kRamp;
  if (key == "motorway") return city::road::RoadClass::kMotorway;
  return std::nullopt;
}

[[nodiscard]] const char* road_class_key(city::road::RoadClass value) {
  switch (value) {
    case city::road::RoadClass::kLocal: return "local";
    case city::road::RoadClass::kCollector: return "collector";
    case city::road::RoadClass::kArterial: return "arterial";
    case city::road::RoadClass::kRamp: return "ramp";
    case city::road::RoadClass::kMotorway: return "motorway";
    case city::road::RoadClass::kUnspecified: break;
  }
  return "";
}

[[nodiscard]] bool road_has_auto_marking(
    const city::road::RoadLayoutTemplate& section, city::road::MarkingRole role) {
  return std::any_of(section.boundaries.begin(), section.boundaries.end(),
                     [role](const auto& boundary) {
                       return boundary.marking.enabled &&
                              boundary.marking.role == role;
                     });
}

[[nodiscard]] std::optional<city::road::BoundaryRole> road_boundary_role(
    const std::string& key) {
  if (key == "outer_edge") return city::road::BoundaryRole::kOuterEdge;
  if (key == "curb") return city::road::BoundaryRole::kCurb;
  if (key == "lane_divider") return city::road::BoundaryRole::kLaneDivider;
  if (key == "median_edge") return city::road::BoundaryRole::kMedianEdge;
  return std::nullopt;
}

[[nodiscard]] std::optional<city::road::MarkingPlacement> road_marking_placement(
    const std::string& value) {
  if (value == "center") return city::road::MarkingPlacement::kCenter;
  if (value == "inside") return city::road::MarkingPlacement::kInside;
  if (value == "outside") return city::road::MarkingPlacement::kOutside;
  return std::nullopt;
}

std::optional<city::road::MarkingRole> road_marking_role(
    const std::string& key) {
  if (key == "center_line") return city::road::MarkingRole::kCenterLine;
  if (key == "lane_separator") return city::road::MarkingRole::kLaneSeparator;
  if (key == "carriageway_edge") return city::road::MarkingRole::kCarriagewayEdge;
  if (key == "stop_line") return city::road::MarkingRole::kStopLine;
  if (key == "crosswalk") return city::road::MarkingRole::kCrosswalk;
  return std::nullopt;
}

[[nodiscard]] std::optional<city::road::AutoMarkingPolicy> road_marking_policy(
    const val& marking) {
  const auto role = road_marking_role(marking["role"].as<std::string>());
  const auto style = road_marking_style_id(marking["style"].as<std::string>());
  const auto placement = road_marking_placement(marking["placement"].as<std::string>());
  if (!role.has_value() || !style.has_value() || !placement.has_value())
    return std::nullopt;
  const val paint = marking["paint"];
  return city::road::AutoMarkingPolicy{
      true, *role, *style, *placement,
      city::road::LinePaint{paint["widthM"].as<double>(), paint["dashM"].as<double>(),
                            paint["gapM"].as<double>(), paint["pairGapM"].as<double>()}};
}

[[nodiscard]] city::road::RoadSide road_side_value(const val& input) {
  return input["side"].as<std::string>() == "right"
             ? city::road::RoadSide::kRight
             : city::road::RoadSide::kLeft;
}

[[nodiscard]] city::road::LaneTravelDirection road_lane_direction(int value) {
  return value == 1 ? city::road::LaneTravelDirection::kAgainstSegment
                    : city::road::LaneTravelDirection::kAlongSegment;
}

// The view dies when the heap grows, so the page gets its own copy.
template <typename T>
[[nodiscard]] val road_number_array(const T* data, std::size_t size) {
  return val(emscripten::typed_memory_view(size, data)).call<val>("slice");
}

template <typename Point>
[[nodiscard]] val road_point_array(const std::vector<Point>& points) {
  static_assert(sizeof(Point) % sizeof(double) == 0);
  return road_number_array(reinterpret_cast<const double*>(points.data()),
                           points.size() * (sizeof(Point) / sizeof(double)));
}

// As the page draws them: it keeps the meshes of the whole town, and would copy any other kind.
[[nodiscard]] val drawn_array(const double* data, std::size_t size) {
  static std::vector<float> drawn{};
  drawn.assign(data, data + size);
  return road_number_array(drawn.data(), drawn.size());
}

template <typename Point>
[[nodiscard]] val drawn_array(const std::vector<Point>& points) {
  static_assert(sizeof(Point) % sizeof(double) == 0);
  return drawn_array(reinterpret_cast<const double*>(points.data()), points.size() * (sizeof(Point) / sizeof(double)));
}

[[nodiscard]] val road_mesh_value(const city::road::Mesh& mesh) {
  val material_groups = val::array();
  for (const auto& group : mesh.material_groups) {
    val item = val::object();
    item.set("material", road_material_key(group.style));
    item.set("indexStart", static_cast<double>(group.index_start));
    item.set("indexCount", static_cast<double>(group.index_count));
    material_groups.call<void>("push", item);
  }
  val result = val::object();
  result.set("ownerSegmentId",
             static_cast<double>(mesh.owner_segment_id));
  result.set("material", road_material_key(mesh.style));
  result.set("uvMapping", road_uv_mapping_key(mesh.uv_mapping));
  result.set("vertices", drawn_array(mesh.vertices));
  result.set("indices", road_number_array(mesh.indices.data(), mesh.indices.size()));
  result.set("normals", drawn_array(mesh.normals));
  result.set("uv0", drawn_array(mesh.uv0));
  if (!mesh.laid.empty()) result.set("laid", drawn_array(mesh.laid));
  if (!mesh.beside_m.empty()) result.set("besideM", drawn_array(mesh.beside_m));
  result.set("materialGroups", material_groups);
  return result;
}

// Every vertex carries the mark it belongs to, as the shader reads them:
// length, width, kind and share together, strength.
[[nodiscard]] val road_wear_value(const city::road::WearMesh& mesh) {
  std::vector<double> marks{};
  marks.reserve(mesh.vertices.size() * 4);
  for (const auto& mark : mesh.marks) {
    for (std::uint32_t index = 0; index < mark.vertex_count; ++index) {
      marks.insert(marks.end(), {mark.length_m, mark.width_m,
                                 static_cast<double>(mark.kind) + 0.99 * mark.share, mark.strength});
    }
  }
  val result = val::object();
  result.set("ownerSegmentId", static_cast<double>(mesh.owner_segment_id));
  result.set("vertices", drawn_array(mesh.vertices));
  result.set("indices", road_number_array(mesh.indices.data(), mesh.indices.size()));
  result.set("uv0", drawn_array(mesh.uv0));
  result.set("marks", drawn_array(marks));
  return result;
}

[[nodiscard]] val road_point_value(const city::road::Vec3d& point) {
  val value = val::array();
  value.call<void>("push", point.x);
  value.call<void>("push", point.y);
  value.call<void>("push", point.z);
  return value;
}

[[nodiscard]] val road_pier_value(const city::road::DerivedPier& pier) {
  val left = val::array();
  left.call<void>("push", pier.left.x);
  left.call<void>("push", pier.left.y);
  val columns = val::array();
  for (const double column_m : pier.columns_m) columns.call<void>("push", column_m);
  val result = val::object();
  result.set("segmentId", static_cast<double>(pier.segment_id));
  result.set("position", road_point_value(pier.position));
  result.set("left", left);
  result.set("deckWidthM", pier.deck_width_m);
  result.set("columnWidthM", pier.column_width_m);
  result.set("material", road_material_key(city::road::RenderStyleFromSurface(pier.style_id)));
  result.set("columnsM", columns);
  return result;
}

[[nodiscard]] val road_area_ring_value(const city::road::AreaRing& ring, const city::road::JunctionPlane& plane) {
  val points = val::array();
  for (const auto& point : ring.points) {
    val item = val::object();
    item.set("x", point.position.x);
    item.set("y", point.position.y);
    item.set("z", plane.origin.z + (point.position.x - plane.origin.x) * plane.gradient.x +
                      (point.position.y - plane.origin.y) * plane.gradient.y);
    item.set("radiusM", point.radius_m);
    val mouths = val::array();
    for (const auto node_id : point.mouths) mouths.call<void>("push", static_cast<double>(node_id));
    item.set("mouths", mouths);
    val bays = val::null();
    if (point.bays.kind != city::road::AreaBayKind::kNone) {
      bays = val::object();
      bays.set("kind", std::string(road_area_bay_keys[static_cast<std::size_t>(point.bays.kind) - 1]));
      bays.set("count", point.bays.count);
      bays.set("startM", point.bays.start_m);
      bays.set("lengthM", point.bays.length_m);
      bays.set("widthM", point.bays.width_m);
      bays.set("angleRad", point.bays.angle_rad);
      bays.set("reversed", point.bays.reversed);
      bays.set("lineWidthM", point.bays.paint.width_m);
    }
    item.set("bays", bays);
    points.call<void>("push", item);
  }
  val result = val::object();
  result.set("points", points);
  result.set("edgeTemplateId", static_cast<double>(ring.edge_template));
  result.set("edgeSide", ring.edge_side == city::road::RoadSide::kLeft ? "left" : "right");
  return result;
}

[[nodiscard]] val road_area_value(const city::road::RoadArea& area, const city::road::JunctionPlane& plane) {
  val islands = val::array();
  for (const auto& island : area.islands) islands.call<void>("push", road_area_ring_value(island, plane));
  val result = val::object();
  result.set("id", static_cast<double>(area.id));
  result.set("outline", road_area_ring_value(area.outline, plane));
  result.set("islands", islands);
  result.set("elevationM", area.elevation_m);
  return result;
}

[[nodiscard]] city::road::AreaRing road_area_ring(const val& input) {
  city::road::AreaRing ring{};
  const val points = input["points"];
  for (unsigned at = 0; at < points["length"].as<unsigned>(); ++at) {
    const val item = points[at];
    city::road::AreaPoint point{};
    point.position = {item["x"].as<double>(), item["y"].as<double>()};
    point.radius_m = item["radiusM"].as<double>();
    for (unsigned mouth = 0; mouth < item["mouths"]["length"].as<unsigned>(); ++mouth)
      point.mouths.push_back(item["mouths"][mouth].as<city::road::RoadNodeId>());
    const val bays = item["bays"];
    if (!bays.isNull()) {
      const auto key = std::ranges::find(road_area_bay_keys, bays["kind"].as<std::string>());
      point.bays.kind = static_cast<city::road::AreaBayKind>(key - road_area_bay_keys.begin() + 1);
      point.bays.count = bays["count"].as<unsigned>();
      point.bays.start_m = bays["startM"].as<double>();
      point.bays.length_m = bays["lengthM"].as<double>();
      point.bays.width_m = bays["widthM"].as<double>();
      point.bays.angle_rad = bays["angleRad"].as<double>();
      point.bays.reversed = bays["reversed"].as<bool>();
      point.bays.style_id = city::road::builtin_marking_styles::kWhiteSolid;
      point.bays.paint = {bays["lineWidthM"].as<double>()};
    }
    ring.points.push_back(std::move(point));
  }
  ring.edge_template = input["edgeTemplateId"].as<city::road::RoadLayoutTemplateId>();
  ring.edge_side = input["edgeSide"].as<std::string>() == "left" ? city::road::RoadSide::kLeft
                                                               : city::road::RoadSide::kRight;
  return ring;
}

[[nodiscard]] city::road::RoadArea road_area(const val& input) {
  city::road::RoadArea area{};
  area.id = input["id"].as<city::road::RoadAreaId>();
  area.outline = road_area_ring(input["outline"]);
  for (unsigned at = 0; at < input["islands"]["length"].as<unsigned>(); ++at)
    area.islands.push_back(road_area_ring(input["islands"][at]));
  area.elevation_m = input["elevationM"].as<double>();
  return area;
}

[[nodiscard]] val road_preview_meshes(const city::road::RoadState& state) {
  val meshes = val::array();
  const auto append = [&meshes](const auto& source) {
    for (const auto& mesh : source)
      meshes.call<void>("push", road_mesh_value(mesh));
  };
  append(state.derived().segment_meshes);
  append(state.derived().connection_meshes);
  append(state.derived().junction_meshes);
  append(state.derived().area_meshes);
  append(state.derived().marking_meshes);
  return meshes;
}

[[nodiscard]] city::road::BezierSpan road_span_value(const val& input) {
  const city::road::Vec2d start{
      input["startX"].as<double>(),
      input["startY"].as<double>(),
  };
  const city::road::Vec2d end{
      input["endX"].as<double>(),
      input["endY"].as<double>(),
  };
  const std::string kind = input["kind"].as<std::string>();
  if (kind == "line") {
    return city::road::MakeLine(start, end);
  }
  if (kind == "bezier") {
    const city::road::Vec2d handle_a{
        input["handleAX"].as<double>(),
        input["handleAY"].as<double>(),
    };
    const city::road::Vec2d handle_b{
        input["handleBX"].as<double>(),
        input["handleBY"].as<double>(),
    };
    return city::road::MakeBezier(start, handle_a, handle_b, end);
  }
  return city::road::BezierSpan{};
}

[[nodiscard]] std::optional<city::road::SegmentShapeIntent> road_shape_intent(const val& input) {
  const val kind = input["kind"];
  if (kind.isUndefined()) return std::nullopt;
  const std::string value = kind.as<std::string>();
  if (value == "line") return city::road::SegmentShapeIntent::kStraight;
  if (value == "bezier") return city::road::SegmentShapeIntent::kCurve;
  return std::nullopt;
}

[[nodiscard]] city::road::Path road_path_value(const val& input) {
  const val spans = input["spans"];
  if (!spans.isUndefined()) {
    std::vector<city::road::BezierSpan> path_spans{};
    const unsigned length = spans["length"].as<unsigned>();
    path_spans.reserve(length);
    for (unsigned index = 0; index < length; ++index) {
      path_spans.push_back(road_span_value(spans[index]));
    }
    return city::road::MakePath(std::move(path_spans));
  }
  return city::road::MakePath({road_span_value(input)});
}

[[nodiscard]] val generation_timing_value(const GenerationTiming& timing) {
  val result = val::object();
  result.set("stateCopyMs", timing.state_copy_ms);
  result.set("prepareMs", timing.prepare_ms);
  result.set("checkMs", timing.check_ms);
  result.set("pairsMs", timing.pairs_ms);
  result.set("preflightMs", timing.preflight_ms);
  result.set("intentMs", timing.intent_ms);
  result.set("supportGroupsMs", timing.support_groups_ms);
  result.set("emitMs", timing.emit_ms);
  result.set("saveGraphMs", timing.save_graph_ms);
  result.set("rulesMs", timing.rules_ms);
  result.set("layoutMs", timing.layout_ms);
  result.set("geomMs", timing.geom_ms);
  result.set("drawMs", timing.draw_ms);
  result.set("cacheMs", timing.cache_ms);
  result.set("finishMs", timing.finish_ms);
  result.set("totalMs", timing.total_ms);
  return result;
}

[[nodiscard]] val result_value(bool ok,
                               const std::string& error,
                               CommitFailureCategory failure_category = CommitFailureCategory::kNone,
                               const std::string& reason_code = {}) {
  val result = val::object();
  result.set("ok", ok);
  result.set("error", error);
  const CommitFailureCategory effective_kind =
      ok ? CommitFailureCategory::kNone
         : (failure_category == CommitFailureCategory::kNone ? city::wire::ClassifyCommitFailure(error) : failure_category);
  result.set("failureCategory", static_cast<int>(effective_kind));
  result.set("reasonCode", ok ? std::string{} :
      (reason_code.empty() ? city::wire::DefaultReasonCode(effective_kind) : reason_code));
  return result;
}

template <typename T> [[nodiscard]] T property(const val& object, const char* name) {
  return object[name].as<T>();
}

[[nodiscard]] BundleTemplateId bundle_template_id(int raw) {
  return raw <= 0 ? city::wire::kInvalidBundleTemplateId : static_cast<BundleTemplateId>(raw);
}

[[nodiscard]] city::wire::Transformd transform_value(const val& input) {
  city::wire::Transformd transform{};
  transform.position = {
      property<double>(input, "positionX"),
      property<double>(input, "positionY"),
      property<double>(input, "positionZ"),
  };
  transform.rotation_euler_deg = {
      property<double>(input, "rotationX"),
      property<double>(input, "rotationY"),
      property<double>(input, "rotationZ"),
  };
  transform.scale = {
      property<double>(input, "scaleX"),
      property<double>(input, "scaleY"),
      property<double>(input, "scaleZ"),
  };
  return transform;
}

enum class ModelBootstrap { Configure, Restore };

[[nodiscard]] city::wire::EditResult<bool> apply_model_bootstrap(CoreState& state, const val& input,
                                                                ModelBootstrap mode) {
  city::wire::EditResult<bool> result{};
  CoreState trial = state;
  const val assemblies = input["assemblies"];
  const std::size_t assembly_count = assemblies["length"].as<std::size_t>();
  std::vector<city::wire::ModelAssemblyTemplate> changed{};
  for (std::size_t assembly_index = 0; assembly_index < assembly_count; ++assembly_index) {
    const val assembly_input = assemblies[assembly_index];
    city::wire::ModelAssemblyTemplate assembly{};
    assembly.id = property<city::wire::ModelAssemblyTemplateId>(assembly_input, "id");
    const val parts = assembly_input["parts"];
    const std::size_t part_count = parts["length"].as<std::size_t>();
    assembly.parts.reserve(part_count);
    for (std::size_t part_index = 0; part_index < part_count; ++part_index) {
      const val part_input = parts[part_index];
      city::wire::ModelDescriptor descriptor{};
      descriptor.measurement.name = property<std::string>(part_input, "descriptorName");
      descriptor.measurement.version = property<std::uint64_t>(part_input, "descriptorVersion");
      const val sockets = part_input["sockets"];
      const std::size_t socket_count = sockets["length"].as<std::size_t>();
      descriptor.measurement.sockets.reserve(socket_count);
      for (std::size_t socket_index = 0; socket_index < socket_count; ++socket_index) {
        const val socket_input = sockets[socket_index];
        city::wire::ModelSocket socket{};
        socket.name = property<std::string>(socket_input, "name");
        socket.local_position = {
            property<double>(socket_input, "positionX"),
            property<double>(socket_input, "positionY"),
            property<double>(socket_input, "positionZ"),
        };
        socket.local_direction = {
            property<double>(socket_input, "directionX"),
            property<double>(socket_input, "directionY"),
            property<double>(socket_input, "directionZ"),
        };
        if (!socket_input["cableRadiusM"].isUndefined()) {
          socket.cable_radius_m = property<double>(socket_input, "cableRadiusM");
          socket.cable_rgba = property<std::uint32_t>(socket_input, "cableRgba");
        }
        descriptor.measurement.sockets.push_back(std::move(socket));
      }
      const auto built = city::wire::build_model_assembly_part(
          descriptor, property<std::uint32_t>(part_input, "partId"),
          property<std::string>(part_input, "modelKey"),
          transform_value(part_input["localTransform"]),
          static_cast<city::wire::ModelFitMode>(property<int>(part_input, "fitMode")));
      if (!built.report.conflicts.empty()) {
        result.error = "model bootstrap: " + built.report.conflicts.front().message;
        return result;
      }
      assembly.parts.push_back(built.part);
    }
    const val wire_socket = assembly_input["wireSocket"];
    if (!wire_socket.isNull() && !wire_socket.isUndefined()) {
      assembly.wire_socket = city::wire::AssemblySocketRef{
          property<std::uint32_t>(wire_socket, "partId"),
          property<std::string>(wire_socket, "socketName"),
      };
    }
    const val endpoint_mount_socket = assembly_input["endpointMountSocket"];
    if (!endpoint_mount_socket.isNull() && !endpoint_mount_socket.isUndefined()) {
      assembly.endpoint_mount_socket = city::wire::AssemblySocketRef{
          property<std::uint32_t>(endpoint_mount_socket, "partId"),
          property<std::string>(endpoint_mount_socket, "socketName"),
      };
    }
    if (!assembly_input["poleSpace"].isUndefined()) {
      assembly.pole_space = property<std::string>(assembly_input, "poleSpace");
      assembly.pole_share = property<double>(assembly_input, "poleShare");
    }
    const auto existing = CoreView(trial).model_assembly_templates().find(assembly.id);
    if (existing != CoreView(trial).model_assembly_templates().end()) {
      if (!(existing->second == assembly)) changed.push_back(assembly);
    } else {
      const auto registered = trial.RegisterModelAssemblyTemplate(assembly);
      if (!registered.ok) {
        result.error = registered.error;
        return result;
      }
    }
  }
  if (!changed.empty()) {
    const auto updated = trial.UpdateModelAssemblyTemplates(changed);
    if (!updated.ok) {
      result.error = updated.error;
      return result;
    }
  }

  const val pole_assignments = input["poleAssignments"];
  const std::size_t pole_assignment_count = pole_assignments["length"].as<std::size_t>();
  for (std::size_t index = 0; index < pole_assignment_count; ++index) {
    const val assignment = pole_assignments[index];
    const PoleTypeId pole_type_id = property<PoleTypeId>(assignment, "poleTypeId");
    const auto pole_type_it = CoreView(trial).pole_types().find(pole_type_id);
    if (pole_type_it == CoreView(trial).pole_types().end()) {
      result.error = "model bootstrap: pole type is missing";
      return result;
    }
    auto pole_type = pole_type_it->second;
    pole_type.pole_visual_assembly_id =
        property<city::wire::ModelAssemblyTemplateId>(assignment, "assemblyId");
    pole_type.radius_base_m = property<double>(assignment, "radiusBaseM");
    pole_type.radius_top_m = property<double>(assignment, "radiusTopM");
    const auto updated = trial.UpdatePoleTypeDefinition(pole_type);
    if (!updated.ok) {
      result.error = updated.error;
      return result;
    }
  }

  const val bundle_assignments = input["bundleAssignments"];
  const std::size_t bundle_assignment_count = bundle_assignments["length"].as<std::size_t>();
  for (std::size_t index = 0; index < bundle_assignment_count; ++index) {
    const val assignment = bundle_assignments[index];
    const BundleTemplateId id = property<BundleTemplateId>(assignment, "bundleTemplateId");
    const auto bundle_it = CoreView(trial).bundle_templates().find(id);
    if (bundle_it == CoreView(trial).bundle_templates().end()) {
      result.error = "model bootstrap: bundle template is missing";
      return result;
    }
    auto bundle_template = bundle_it->second;
    bundle_template.row_fixture_assembly_id =
        property<city::wire::ModelAssemblyTemplateId>(assignment, "rowAssemblyId");
    bundle_template.endpoint_fixture_assembly_id =
        property<city::wire::ModelAssemblyTemplateId>(assignment, "endpointAssemblyId");
    const auto assembly_id = [&](const char* key) -> city::wire::ModelAssemblyTemplateId {
      return assignment[key].isUndefined() ? city::wire::kInvalidModelAssemblyTemplateId
                                            : property<city::wire::ModelAssemblyTemplateId>(assignment, key);
    };
    bundle_template.inline_assembly_id = assembly_id("inlineAssemblyId");
    bundle_template.support_branch_assembly_id = assembly_id("supportBranchAssemblyId");
    bundle_template.tap_assembly_id = assembly_id("tapAssemblyId");
    bundle_template.outlet_binding_assembly_id = assembly_id("outletBindingAssemblyId");
    if (mode == ModelBootstrap::Configure) {
      const auto placement = [&](const char* key, double current) -> double {
        return assignment[key].isUndefined() ? current : property<double>(assignment, key);
      };
      bundle_template.tap_inset_m = placement("tapInsetM", bundle_template.tap_inset_m);
      bundle_template.inline_min_span_m = placement("inlineMinSpanM", bundle_template.inline_min_span_m);
      bundle_template.inline_distance_m = placement("inlineDistanceM", bundle_template.inline_distance_m);
      bundle_template.inline_fraction = placement("inlineFraction", bundle_template.inline_fraction);
      bundle_template.inline_clearance_m = placement("inlineClearanceM", bundle_template.inline_clearance_m);
    }
    const auto updated = trial.UpdateBundleTemplate(bundle_template);
    if (!updated.ok) {
      result.error = updated.error;
      return result;
    }
  }

  state = std::move(trial);
  result.ok = true;
  result.value = true;
  return result;
}

class WireState {
public:
  WireState() : state_(std::make_unique<CoreState>()) { state_->EnableHistory(); }

  val generate(const val& flat_points, const val& bundle_template_ids, double interval_m, int pole_type_id,
               const val& counts, int direction_mode, double max_tilt_deg,
               const val& node_specs = val::undefined()) {
    const std::size_t count = bundle_template_ids["length"].as<std::size_t>();
    if (count == 0 || counts["length"].as<std::size_t>() != count) {
      return result_value(false, "bundle template ids and counts must be non-empty and aligned");
    }
    val placements = val::array();
    for (std::size_t index = 0; index < count; ++index) {
      const BundleTemplateId id = bundle_template_id(bundle_template_ids[index].as<int>());
      const auto template_it = CoreView(*state_).bundle_templates().find(id);
      if (template_it == CoreView(*state_).bundle_templates().end()) {
        return result_value(false, "bundle template is missing");
      }
      val placement = val::object();
      placement.set("bundleTemplateId", static_cast<int>(id));
      placement.set("count", counts[index]);
      placement.set("explicit", false);
      placement.set("height", 0.0);
      placement.set("offset", 0.0);
      placement.set("spacing", template_it->second.default_spacing_m);
      placements.set(index, placement);
    }
    return generate_placements(flat_points, placements, interval_m, pole_type_id,
                               direction_mode, max_tilt_deg, node_specs);
  }

  val generate_placements(const val& flat_points, const val& bundle_placements, double interval_m,
                          int pole_type_id, int direction_mode, double max_tilt_deg,
                          const val& node_specs = val::undefined()) {
    return run_placements(*state_, flat_points, bundle_placements, interval_m, pole_type_id,
                          direction_mode, max_tilt_deg, node_specs, false);
  }

  val generate_bundle_variation(const val& flat_points, const val& rules, double route_seed,
                                int preferred_side_sign, double interval_m, int pole_type_id,
                                int direction_mode, double max_tilt_deg,
                                const val& node_specs = val::undefined()) {
    return run_placements(*state_, flat_points, val::array(), interval_m, pole_type_id,
                          direction_mode, max_tilt_deg, node_specs, false,
                          rules, route_seed, preferred_side_sign);
  }

  val extend_bundle_variation(const std::string& variation_id, const val& flat_points,
                              double interval_m,
                              int pole_type_id, int direction_mode, double max_tilt_deg,
                              const val& node_specs = val::undefined()) {
    return run_placements(*state_, flat_points, val::array(), interval_m, pole_type_id,
                          direction_mode, max_tilt_deg, node_specs, false,
                          val::undefined(), 0.0, 0,
                          static_cast<ObjectId>(std::stoull(variation_id)));
  }

  val preview_bundle_variation(const val& flat_points, const val& rules,
                               double route_seed, int preferred_side_sign,
                               double interval_m, int pole_type_id,
                               int direction_mode, double max_tilt_deg,
                               const val& node_specs = val::undefined()) {
    city::wire::CoreStateRehearsal rehearsal(*state_);
    return run_placements(rehearsal.state(), flat_points, val::array(), interval_m,
                          pole_type_id, direction_mode, max_tilt_deg,
                          node_specs, true, rules, route_seed,
                          preferred_side_sign);
  }

  val preview_extend_bundle_variation(
      const std::string& variation_id, const val& flat_points,
      double interval_m, int pole_type_id, int direction_mode,
      double max_tilt_deg, const val& node_specs = val::undefined()) {
    city::wire::CoreStateRehearsal rehearsal(*state_);
    return run_placements(
        rehearsal.state(), flat_points, val::array(), interval_m, pole_type_id,
        direction_mode, max_tilt_deg, node_specs, true, val::undefined(), 0.0,
        0, static_cast<ObjectId>(std::stoull(variation_id)));
  }

  val preview_placements(const val& flat_points, const val& bundle_placements, double interval_m,
                         int pole_type_id, int direction_mode, double max_tilt_deg,
                         const val& node_specs = val::undefined()) {
    city::wire::CoreStateRehearsal rehearsal(*state_);
    return run_placements(rehearsal.state(), flat_points, bundle_placements, interval_m, pole_type_id,
                          direction_mode, max_tilt_deg, node_specs, true);
  }

  val resolve_branch_pick(const val& input, const val& selected_bundle_template_ids) {
    return resolve_branch_pick_on(*state_, input, selected_bundle_template_ids);
  }

  val preview_resolve_branch_pick(const val& input, const val& selected_bundle_template_ids) {
    city::wire::CoreStateRehearsal rehearsal(*state_);
    return resolve_branch_pick_on(rehearsal.state(), input, selected_bundle_template_ids);
  }

  val resolve_bundle_variation_branch_pick(
      const val& input, const std::string& variation_id) {
    return resolve_branch_pick_on(
        *state_, input, val::array(),
        static_cast<ObjectId>(std::stoull(variation_id)));
  }

private:
  val run_placements(CoreState& target, const val& flat_points, const val& bundle_placements,
                     double interval_m, int pole_type_id, int direction_mode, double max_tilt_deg,
                     const val& node_specs, bool include_preview_scene,
                     const val& variation_rules = val::undefined(), double route_seed = 0.0,
                     int preferred_side_sign = 0,
                     ObjectId variation_id = city::wire::kInvalidObjectId) {
    const std::size_t value_count = flat_points["length"].as<std::size_t>();
    if (value_count % 3 != 0) {
      return result_value(false, "point array length must be divisible by 3");
    }

    BackboneSpec spec{};
    spec.path.polyline.reserve(value_count / 3);
    for (std::size_t index = 0; index < value_count; index += 3) {
      spec.path.polyline.push_back(
          Vec3d{flat_points[index].as<double>(), flat_points[index + 1].as<double>(),
                flat_points[index + 2].as<double>()});
    }
    if (!node_specs.isUndefined() && !node_specs.isNull()) {
      const std::size_t node_spec_count = node_specs["length"].as<std::size_t>();
      for (std::size_t index = 0; index < node_spec_count; ++index) {
        const val item = node_specs[index];
        BackboneInputSpec::NodeSpec node_spec{};
        node_spec.point_index = item["pointIndex"].as<std::size_t>();
        node_spec.support_kind = static_cast<SupportKind>(item["supportKind"].as<int>());
        const std::string node_id = item["nodeId"].as<std::string>();
        if (!node_id.empty() && node_id != "0") {
          node_spec.node_id = static_cast<ObjectId>(std::stoull(node_id));
        }
        spec.path.node_specs.push_back(node_spec);
      }
    }
    spec.interval_m = interval_m;
    spec.pole_type_id = static_cast<PoleTypeId>(pole_type_id);
    spec.direction_mode = static_cast<city::wire::PathDirectionMode>(direction_mode);
    spec.pole_placement.enable_tilt = max_tilt_deg > 0.0;
    spec.pole_placement.max_tilt_deg = max_tilt_deg;

    const bool generate_variation = !variation_rules.isUndefined() && !variation_rules.isNull();
    const std::size_t bundle_count = bundle_placements["length"].as<std::size_t>();
    if (bundle_count == 0 && !generate_variation &&
        variation_id == city::wire::kInvalidObjectId) {
      return result_value(false, "backbone unsupported: bundle placements must be non-empty");
    }
    for (std::size_t index = 0; index < bundle_count; ++index) {
      const val placement = bundle_placements[index];
      const BundleTemplateId id = bundle_template_id(placement["bundleTemplateId"].as<int>());
      if (id == city::wire::kInvalidBundleTemplateId) {
        return result_value(false, "bundle template id is invalid");
      }
      const auto template_it = CoreView(target).bundle_templates().find(id);
      if (template_it == CoreView(target).bundle_templates().end()) {
        return result_value(false, "bundle template is missing");
      }
      BackboneBundleSpec bundle{};
      bundle.bundle_template_id = id;
      const val placement_id = placement["id"];
      if (!placement_id.isUndefined() && !placement_id.isNull()) {
        bundle.placement_key = placement_id.as<std::uint64_t>();
      }
      bundle.layer = template_it->second.default_layer;
      bundle.count = placement["count"].as<int>();
      bundle.placement_explicit = placement["explicit"].as<bool>();
      bundle.height_m = placement["height"].as<double>();
      bundle.lateral_m = placement["offset"].as<double>();
      bundle.spacing_m = placement["spacing"].as<double>();
      const val generated_bundle_id = placement["generatedBundleId"];
      if (!generated_bundle_id.isUndefined() && !generated_bundle_id.isNull()) {
        const std::string value = generated_bundle_id.as<std::string>();
        if (!value.empty() && value != "0") {
          bundle.source_bundle_id = static_cast<ObjectId>(std::stoull(value));
          if (variation_id != city::wire::kInvalidObjectId) {
            bundle.existing_bundle_id = bundle.source_bundle_id;
          }
        }
      }
      spec.bundles.push_back(bundle);
    }

    city::wire::EditResult<city::wire::GenerateBundleFromPathResult> generated{};
    ObjectId resolved_variation_id = variation_id;
    if (generate_variation) {
      city::wire::RouteBundleVariationInput descriptor{};
      descriptor.route_seed = static_cast<std::uint64_t>(route_seed);
      descriptor.preferred_side_sign = preferred_side_sign;
      descriptor.pole_type_id = static_cast<PoleTypeId>(pole_type_id);
      const std::size_t rule_count = variation_rules["length"].as<std::size_t>();
      descriptor.rules.reserve(rule_count);
      for (std::size_t index = 0; index < rule_count; ++index) {
        const val item = variation_rules[index];
        city::wire::RandomBackboneBundleRule rule{};
        rule.bundle_template_id = ::bundle_template_id(property<int>(item, "bundleTemplateId"));
        rule.min_instances = property<int>(item, "minInstances");
        rule.max_instances = property<int>(item, "maxInstances");
        rule.conductor_count = property<int>(item, "conductorCount");
        rule.height_min_m = property<double>(item, "heightMin");
        rule.height_max_m = property<double>(item, "heightMax");
        rule.lateral_abs_min_m = property<double>(item, "lateralAbsMin");
        rule.lateral_abs_max_m = property<double>(item, "lateralAbsMax");
        descriptor.rules.push_back(rule);
      }
      const auto variation = target.GenerateBackboneBundleVariation(spec, descriptor);
      generated.ok = variation.ok;
      generated.error = variation.error;
      generated.failure_category = variation.failure_category;
      generated.reason_code = variation.reason_code;
      generated.change_set = variation.change_set;
      generated.value = variation.value.generation;
      resolved_variation_id = variation.value.variation_id;
    } else if (variation_id != city::wire::kInvalidObjectId) {
      generated = target.ExtendBackboneBundleVariation(variation_id, spec);
    } else {
      generated = target.GenerateFromBackboneSpec(spec);
    }
    val result = result_value(generated.ok, generated.error,
                              generated.effective_failure_category(), generated.reason_code);
    result.set("generatedPoleCount", generated.value.generated_pole_ids.size());
    result.set("generatedSpanCount", generated.value.generated_span_ids.size());
    val generated_bundle_ids = val::array();
    for (std::size_t index = 0; index < generated.value.bundle_ids.size(); ++index) {
      generated_bundle_ids.set(index, std::to_string(generated.value.bundle_ids[index]));
    }
    result.set("generatedBundleIds", generated_bundle_ids);
    val generated_pole_ids = val::array();
    for (std::size_t index = 0; index < generated.value.generated_pole_ids.size(); ++index) {
      generated_pole_ids.set(index, std::to_string(generated.value.generated_pole_ids[index]));
    }
    result.set("generatedPoleIds", generated_pole_ids);
    val generated_node_ids = val::array();
    for (std::size_t index = 0; index < generated.value.generated_node_ids.size(); ++index) {
      generated_node_ids.set(index, std::to_string(generated.value.generated_node_ids[index]));
    }
    result.set("generatedNodeIds", generated_node_ids);
    val generated_span_ids = val::array();
    for (std::size_t index = 0; index < generated.value.generated_span_ids.size(); ++index) {
      generated_span_ids.set(index, std::to_string(generated.value.generated_span_ids[index]));
    }
    result.set("generatedSpanIds", generated_span_ids);
    if (resolved_variation_id != city::wire::kInvalidObjectId) {
      result.set("variationId", std::to_string(resolved_variation_id));
    }
    result.set("totalMs", generated.value.timing.total_ms);
    result.set("timing", generation_timing_value(generated.value.timing));
    if (include_preview_scene && generated.ok) {
      // A preview shows the lines it just drew, so it ships those instead of a
      // reading of the whole world.
      city::wire::VisualPartUpdate drawn = target.take_visual_part_update();
      const val scene = drawn.whole_cache ? visual_scene_for(target, nullptr)
                                          : visual_scene_for(target, &drawn);
      for (const char* key : {"partCount", "partFields", "partText", "modelCount",
                              "standaloneModelCount", "modelFields", "modelText", "samples"}) {
        result.set(key, scene[key]);
      }
      val poles = val::array();
      std::size_t pole_index = 0;
      for (ObjectId pole_id : generated.value.generated_pole_ids) {
        const auto* pole = CoreView(target).poles().find(pole_id);
        if (pole == nullptr) continue;
        poles.set(pole_index++, pole_value(*pole));
      }
      result.set("poles", poles);
    }
    return result;
  }

  val resolve_branch_pick_on(
      CoreState& target, const val& input,
      const val& selected_bundle_template_ids,
      ObjectId variation_id = city::wire::kInvalidObjectId) {
    PickResult pick{};
    pick.hit_kind = static_cast<PickHitKind>(property<int>(input, "hitKind"));
    const std::string hit_id = property<std::string>(input, "hitId");
    if (!hit_id.empty() && hit_id != "0") {
      pick.hit_id = static_cast<ObjectId>(std::stoull(hit_id));
    }
    pick.hit_pos_world = Vec3d{
        property<double>(input, "hitX"),
        property<double>(input, "hitY"),
        property<double>(input, "hitZ"),
    };
    pick.has_segment_endpoints = property<bool>(input, "hasSegmentEndpoints");
    const std::string segment_node_a_id = property<std::string>(input, "segmentNodeAId");
    const std::string segment_node_b_id = property<std::string>(input, "segmentNodeBId");
    if (!segment_node_a_id.empty() && segment_node_a_id != "0") {
      pick.segment_node_a_id = static_cast<ObjectId>(std::stoull(segment_node_a_id));
    }
    if (!segment_node_b_id.empty() && segment_node_b_id != "0") {
      pick.segment_node_b_id = static_cast<ObjectId>(std::stoull(segment_node_b_id));
    }
    pick.segment_endpoint_a_world = Vec3d{
        property<double>(input, "segmentEndpointAX"),
        property<double>(input, "segmentEndpointAY"),
        property<double>(input, "segmentEndpointAZ"),
    };
    pick.segment_endpoint_b_world = Vec3d{
        property<double>(input, "segmentEndpointBX"),
        property<double>(input, "segmentEndpointBY"),
        property<double>(input, "segmentEndpointBZ"),
    };

    ResolveBranchPickOptions options{};
    options.create_midair_node = true;
    options.create_midair_node_set = true;
    const std::size_t selected_count = selected_bundle_template_ids["length"].as<std::size_t>();
    options.selected_bundle_template_ids.reserve(selected_count);
    for (std::size_t index = 0; index < selected_count; ++index) {
      const BundleTemplateId id = bundle_template_id(selected_bundle_template_ids[index].as<int>());
      if (id != city::wire::kInvalidBundleTemplateId) {
        options.selected_bundle_template_ids.push_back(id);
      }
    }

    const auto resolved = variation_id == city::wire::kInvalidObjectId
                              ? target.ResolveBranchPick(pick, options)
                              : target.ResolveBackboneBundleVariationBranchPick(
                                    variation_id, pick);
    val output = result_value(resolved.ok, resolved.error,
                              resolved.effective_failure_category(), resolved.reason_code);
    output.set("positionX", resolved.value.position.x);
    output.set("positionY", resolved.value.position.y);
    output.set("positionZ", resolved.value.position.z);
    output.set("supportKind", static_cast<int>(resolved.value.support_kind));
    output.set("nodeId", std::to_string(resolved.value.resolved_node_id));
    return output;
  }

public:

  [[nodiscard]] val clear_pending_support_nodes() {
    const auto cleared = state_->ClearPendingSupportNodes();
    return result_value(cleared.ok, cleared.error,
                        cleared.effective_failure_category(), cleared.reason_code);
  }

  [[nodiscard]] val last_generation_timing() const {
    return generation_timing_value(CoreView(*state_).last_generation_timing());
  }



  val visual_scene() {
    state_->take_visual_part_update();
    return visual_scene_for(*state_, nullptr);
  }

  // What the viewer has yet to apply. Reading the whole world back costs more
  // than the edit that changed a few spans of it.
  val visual_scene_update() {
    city::wire::VisualPartUpdate update = state_->take_visual_part_update();
    return update.whole_cache ? visual_scene_for(*state_, nullptr)
                              : visual_scene_for(*state_, &update);
  }

private:
  val visual_scene_for(const CoreState& source, const city::wire::VisualPartUpdate* update) {
    if (update) return encode_scene(source, update, update->added);
    return encode_scene(source, nullptr, source.visual_curve_parts().parts);
  }

  template<class Parts>
  val encode_scene(const CoreState& source, const city::wire::VisualPartUpdate* update, const Parts& parts) {
    const CoreView view(source);
    sample_buffer_.clear();
    std::size_t sample_value_count = 0;
    for (const auto& part : parts) {
      sample_value_count += part.samples.size() * 3;
    }
    if (update == nullptr) {
      for (const city::wire::Span& span : view.spans().items()) {
        const city::wire::SpanVisualCacheEntry* visual = view.find_span_visual_cache(span.id);
        if (visual == nullptr) continue;
        sample_value_count += visual->parts.size() * 6;
      }
    }
    sample_buffer_.reserve(sample_value_count);
    part_fields_.clear();
    part_text_.clear();
    std::size_t descriptor_index = 0;
    for (std::size_t index = 0; index < parts.size(); ++index) {
      const auto& part = parts[index];
      const std::size_t sample_offset = sample_buffer_.size();
      for (const Vec3d& point : part.samples) {
        sample_buffer_.push_back(point.x);
        sample_buffer_.push_back(point.y);
        sample_buffer_.push_back(point.z);
      }
      part_text_.append(part_key_for(part));
      part_text_.push_back('\n');
      part_text_.append(std::to_string(part.source_version));
      part_text_.push_back('\n');
      part_text_.append(std::to_string(part.source_node_id));
      part_text_.push_back('\n');
      part_text_.append(std::to_string(part.source_edge_id));
      part_text_.push_back('\n');
      part_text_.append(std::to_string(part.source_span_id));
      part_text_.push_back('\n');
      part_text_.append(std::to_string(part.source_bundle_id));
      part_text_.push_back('\n');
      part_fields_.push_back(static_cast<double>(sample_offset));
      part_fields_.push_back(static_cast<double>(part.samples.size()));
      part_fields_.push_back(static_cast<double>(part.kind));
      part_fields_.push_back(static_cast<double>(part.supplemental_kind));
      part_fields_.push_back(part.wire_radius_m);
      part_fields_.push_back(static_cast<double>(part.material_style));
      part_fields_.push_back(static_cast<double>(part.color_rgba));
      part_fields_.push_back(static_cast<double>(part.bundle_template_id));
      part_fields_.push_back(static_cast<double>(part.lane_index));
      part_fields_.push_back(static_cast<double>(part.cable_run_id));
      part_fields_.push_back(part.resolved_helix_radius_m);
      part_fields_.push_back(static_cast<double>(part.fittings.size()));
      part_fields_.push_back(part.tied_to_messenger ? 1.0 : 0.0);
      ++descriptor_index;
    }
    val result = val::object();
    result.set("partCount", descriptor_index);
    result.set("partFields",
               val(emscripten::typed_memory_view(part_fields_.size(), part_fields_.data())));
    result.set("partText", part_text_);
    result.set("whole", update == nullptr);
    if (update != nullptr) {
      removed_text_.clear();
      for (const auto& part : update->removed) {
        removed_text_.append(part_key_for(part));
        removed_text_.push_back('\n');
      }
      result.set("removedCount", update->removed.size());
      result.set("removedText", removed_text_);
    }
    model_fields_.clear();
    model_text_.clear();
    std::size_t model_index = 0;
    const auto append_model = [&](const city::wire::VisualModelInstance& instance) {
      model_text_.append(instance.stable_key);
      model_text_.push_back('\n');
      model_text_.append(instance.model_key);
      model_text_.push_back('\n');
      model_text_.append(std::to_string(instance.content_version));
      model_text_.push_back('\n');
      model_fields_.push_back(instance.world_transform.position.x);
      model_fields_.push_back(instance.world_transform.position.y);
      model_fields_.push_back(instance.world_transform.position.z);
      model_fields_.push_back(instance.world_transform.rotation_euler_deg.x);
      model_fields_.push_back(instance.world_transform.rotation_euler_deg.y);
      model_fields_.push_back(instance.world_transform.rotation_euler_deg.z);
      model_fields_.push_back(instance.world_transform.scale.x);
      model_fields_.push_back(instance.world_transform.scale.y);
      model_fields_.push_back(instance.world_transform.scale.z);
      ++model_index;
    };
    const bool whole_models = update == nullptr || update->whole_models;
    if (whole_models) {
      for (const auto& instance : source.visual_model_instances().instances) append_model(instance);
    } else {
      for (const auto& instance : update->models_added) append_model(instance);
      removed_model_text_.clear();
      for (const auto& removed : update->models_removed) {
        removed_model_text_.append(removed.stable_key);
        removed_model_text_.push_back('\n');
      }
      result.set("removedModelCount", update->models_removed.size());
      result.set("removedModelText", removed_model_text_);
    }
    result.set("wholeModels", whole_models);
    const std::size_t standalone_models = model_index;
    for (const auto& part : parts) {
      for (const auto& instance : part.fittings) append_model(instance);
    }
    result.set("standaloneModelCount", standalone_models);
    result.set("modelCount", model_index);
    result.set("modelFields",
               val(emscripten::typed_memory_view(model_fields_.size(), model_fields_.data())));
    result.set("modelText", model_text_);
    result.set("samples", val(emscripten::typed_memory_view(sample_buffer_.size(), sample_buffer_.data())));
    return result;
  }

  static val pole_value(const city::wire::Pole& pole) {
    val output = val::object();
    output.set("id", std::to_string(pole.id));
    output.set("poleTypeId", static_cast<int>(pole.pole_type_id));
    output.set("height", pole.height_m);
    output.set("positionX", pole.world_transform.position.x);
    output.set("positionY", pole.world_transform.position.y);
    output.set("positionZ", pole.world_transform.position.z);
    output.set("rotationX", pole.world_transform.rotation_euler_deg.x);
    output.set("rotationY", pole.world_transform.rotation_euler_deg.y);
    output.set("rotationZ", pole.world_transform.rotation_euler_deg.z);
    output.set("scaleX", pole.world_transform.scale.x);
    output.set("scaleY", pole.world_transform.scale.y);
    output.set("scaleZ", pole.world_transform.scale.z);
    return output;
  }

public:

  val configure_model_assemblies(const val& input) {
    const auto configured = apply_model_bootstrap(*state_, input, ModelBootstrap::Configure);
    state_->EnableHistory();
    return result_value(configured.ok, configured.error);
  }

  [[nodiscard]] std::size_t pole_count() const {
    return CoreView(*state_).poles().size();
  }

  [[nodiscard]] val pole(std::size_t index) const {
    const auto& poles = CoreView(*state_).poles();
    const auto* pole = poles.at_index(index);
    if (pole == nullptr) {
      throw std::out_of_range("pole index is out of range");
    }
    return pole_value(*pole);
  }

  [[nodiscard]] std::size_t port_count() const {
    return CoreView(*state_).ports().size();
  }

  void append_text(const std::string& value) {
    list_text_.append(value);
    list_text_.push_back('\n');
  }

  void append_transform(const city::wire::Transformd& transform) {
    list_fields_.push_back(transform.position.x);
    list_fields_.push_back(transform.position.y);
    list_fields_.push_back(transform.position.z);
    list_fields_.push_back(transform.rotation_euler_deg.x);
    list_fields_.push_back(transform.rotation_euler_deg.y);
    list_fields_.push_back(transform.rotation_euler_deg.z);
    list_fields_.push_back(transform.scale.x);
    list_fields_.push_back(transform.scale.y);
    list_fields_.push_back(transform.scale.z);
  }

  [[nodiscard]] val packed_list(std::size_t count) const {
    val out = val::object();
    out.set("count", count);
    out.set("fields", val(emscripten::typed_memory_view(list_fields_.size(), list_fields_.data())));
    out.set("text", list_text_);
    return out;
  }

  static val port_value(const city::wire::Port& port) {
    val output = val::object();
    output.set("id", std::to_string(port.id));
    output.set("ownerPoleId", std::to_string(port.owner_pole_id));
    output.set("x", port.world_position.x);
    output.set("y", port.world_position.y);
    output.set("z", port.world_position.z);
    output.set("category", static_cast<int>(port.category));
    output.set("layer", port.template_layer);
    return output;
  }

  // One row of numbers for every house, in the order of serviceNumbers() of the page.
  [[nodiscard]] val service_lines(const val& row, const val& input) {
    const std::vector<double> numbers = emscripten::convertJSArrayToNumberVector<double>(row);
    std::size_t at = 0;
    const auto next = [&] { return at < numbers.size() ? numbers[at++] : throw std::invalid_argument("service lines: too few numbers"); };
    std::vector<city::wire::ServiceTarget> targets{};
    city::wire::ServiceChoices before{};
    while (at < numbers.size()) {
      city::wire::ServiceTarget& target = targets.emplace_back();
      target.key = std::to_string(targets.size() - 1);
      const auto pole_id = static_cast<city::wire::ObjectId>(next());
      const double entry = next();
      if (entry >= 0.0) before.emplace(target.key, city::wire::ServiceChoice{pole_id, static_cast<std::size_t>(entry)});
      target.ground_m = next();
      for (double left = next(); left > 0.0; left -= 1.0) {
        city::wire::ServiceEntry& into = target.entries.emplace_back();
        for (double* value : {&into.point.x, &into.point.y, &into.point.z, &into.heading_rad, &into.arc_rad, &into.pole_radius_m}) *value = next();
        for (double points = next(); points > 0.0; points -= 1.0) {
          city::wire::Vec3d& along = into.run.emplace_back();
          for (double* value : {&along.x, &along.y, &along.z}) *value = next();
        }
      }
      target.obstacle_top_m = next();
      for (auto* outline : {&target.obstacle, &target.ground}) {
        for (double left = next(); left > 0.0; left -= 1.0) {
          const double x = next();
          outline->push_back({x, next(), 0.0});
        }
      }
    }
    const city::wire::ServicePlan plan = city::wire::plan_service_lines(
        CoreView(*state_), targets,
        {input["longestM"].as<double>(), input["overRoadM"].as<double>(), input["clearOfOthersM"].as<double>(),
         input["stayM"].as<double>()},
        before);
    std::vector<double> choices(targets.size() * 2, 0.0);
    for (std::size_t index = 0; index < targets.size(); ++index) {
      const auto found = plan.choices.find(targets[index].key);
      choices[index * 2] = found == plan.choices.end() ? 0.0 : static_cast<double>(found->second.pole_id);
      choices[index * 2 + 1] = found == plan.choices.end() ? -1.0 : static_cast<double>(found->second.entry);
    }
    std::vector<double> lines{};
    std::vector<double> points{};
    for (const city::wire::ServiceLine& line : plan.lines) {
      lines.insert(lines.end(), {std::stod(line.key), static_cast<double>(line.kind), static_cast<double>(line.points.size())});
      for (const city::wire::Vec3d& point : line.points) points.insert(points.end(), {point.x, point.y, point.z});
    }
    std::vector<double> parts{};
    for (const city::wire::ServicePart& part : plan.parts) {
      parts.insert(parts.end(), {std::stod(part.key), static_cast<double>(part.kind)});
      for (const city::wire::Vec3d& value : {part.at, part.along, part.up})
        parts.insert(parts.end(), {value.x, value.y, value.z});
    }
    val result = val::object();
    for (const auto& [name, values] : {std::pair{"choices", &choices}, {"lines", &lines}, {"points", &points}, {"parts", &parts}})
      result.set(name, val(emscripten::typed_memory_view(values->size(), values->data())).call<val>("slice"));
    return result;
  }

  // In and out as rows of numbers, in the order of stay_wires.ts of the page.
  [[nodiscard]] val stay_wires(const val& row) {
    const std::vector<double> numbers = emscripten::convertJSArrayToNumberVector<double>(row);
    std::size_t at = 0;
    const auto next = [&] { return at < numbers.size() ? numbers[at++] : throw std::invalid_argument("stay wires: too few numbers"); };
    std::vector<city::wire::StayObstacle> obstacles{};
    std::vector<std::vector<Vec3d>> street_edges(static_cast<std::size_t>(next()));
    for (std::vector<Vec3d>& line : street_edges) {
      for (double left = next(); left > 0.0; left -= 1.0) {
        const double x = next();
        const double y = next();
        line.push_back({x, y, next()});
      }
    }
    while (at < numbers.size()) {
      city::wire::StayObstacle& obstacle = obstacles.emplace_back();
      obstacle.street = next() != 0.0;
      obstacle.over_m = next();
      obstacle.hollow = next() != 0.0;
      for (double left = next(); left > 0.0; left -= 1.0) {
        const double x = next();
        obstacle.outline.push_back({x, next(), 0.0});
      }
    }
    std::vector<double> stays{};
    for (const city::wire::StayWire& stay : city::wire::plan_stay_wires(CoreView(*state_), obstacles, street_edges))
      stays.insert(stays.end(), {static_cast<double>(stay.pole_id), stay.top.x, stay.top.y, stay.top.z, stay.foot.x, stay.foot.y, stay.foot.z});
    return val(emscripten::typed_memory_view(stays.size(), stays.data())).call<val>("slice");
  }

  [[nodiscard]] val ports() {
    list_fields_.clear();
    list_text_.clear();
    std::size_t count = 0;
    for (const city::wire::Port& port : CoreView(*state_).ports().items()) {
      append_text(std::to_string(port.id));
      append_text(std::to_string(port.owner_pole_id));
      list_fields_.push_back(port.world_position.x);
      list_fields_.push_back(port.world_position.y);
      list_fields_.push_back(port.world_position.z);
      list_fields_.push_back(static_cast<double>(port.category));
      list_fields_.push_back(static_cast<double>(port.template_layer));
      ++count;
    }
    return packed_list(count);
  }

  static ObjectId object_id_of(const std::string& text) {
    return text.empty() || text == "0" ? city::wire::kInvalidObjectId
                                       : static_cast<ObjectId>(std::stoull(text));
  }

  void append_port(const city::wire::Port& port) {
    append_text(std::to_string(port.id));
    append_text(std::to_string(port.owner_pole_id));
    list_fields_.push_back(port.world_position.x);
    list_fields_.push_back(port.world_position.y);
    list_fields_.push_back(port.world_position.z);
    list_fields_.push_back(static_cast<double>(port.category));
    list_fields_.push_back(static_cast<double>(port.template_layer));
  }

  [[nodiscard]] val ports_of_pole(const std::string& pole_id_text) {
    list_fields_.clear();
    list_text_.clear();
    std::size_t count = 0;
    const CoreView view(*state_);
    const auto owned = view.relation_index().ports_by_pole.find(object_id_of(pole_id_text));
    if (owned != view.relation_index().ports_by_pole.end()) {
      for (const ObjectId port_id : owned->second) {
        const auto* port = view.ports().find(port_id);
        if (port == nullptr) continue;
        append_port(*port);
        ++count;
      }
    }
    return packed_list(count);
  }

  [[nodiscard]] val unowned_ports() {
    list_fields_.clear();
    list_text_.clear();
    std::size_t count = 0;
    const CoreView view(*state_);
    for (const city::wire::Port& port : view.ports().items()) {
      if (view.poles().find(port.owner_pole_id) != nullptr) continue;
      append_port(port);
      ++count;
    }
    return packed_list(count);
  }

  [[nodiscard]] val spans_of_pole(const std::string& pole_id_text) {
    list_fields_.clear();
    list_text_.clear();
    std::size_t count = 0;
    const CoreView view(*state_);
    const auto owned = view.relation_index().ports_by_pole.find(object_id_of(pole_id_text));
    if (owned == view.relation_index().ports_by_pole.end()) return packed_list(count);
    std::vector<ObjectId> span_ids;
    for (const ObjectId port_id : owned->second) {
      const auto spans_it = view.connection_index().spans_by_port.find(port_id);
      if (spans_it == view.connection_index().spans_by_port.end()) continue;
      span_ids.insert(span_ids.end(), spans_it->second.begin(), spans_it->second.end());
    }
    std::sort(span_ids.begin(), span_ids.end());
    span_ids.erase(std::unique(span_ids.begin(), span_ids.end()), span_ids.end());
    for (const ObjectId span_id : span_ids) {
      const auto* span = view.spans().find(span_id);
      if (span == nullptr) continue;
      append_text(std::to_string(span->id));
      append_text(std::to_string(span->port_a_id));
      append_text(std::to_string(span->port_b_id));
      append_text(std::to_string(span->bundle_id));
      ++count;
    }
    return packed_list(count);
  }

  [[nodiscard]] val port(std::size_t index) const {
    const auto* port = CoreView(*state_).ports().at_index(index);
    if (port == nullptr) {
      throw std::out_of_range("port index is out of range");
    }
    return port_value(*port);
  }

  [[nodiscard]] std::size_t span_count() const {
    return CoreView(*state_).spans().size();
  }

  static val span_value(const city::wire::Span& span) {
    val output = val::object();
    output.set("id", std::to_string(span.id));
    output.set("portAId", std::to_string(span.port_a_id));
    output.set("portBId", std::to_string(span.port_b_id));
    output.set("bundleId", std::to_string(span.bundle_id));
    return output;
  }

  [[nodiscard]] val spans() {
    list_fields_.clear();
    list_text_.clear();
    std::size_t count = 0;
    for (const city::wire::Span& span : CoreView(*state_).spans().items()) {
      append_text(std::to_string(span.id));
      append_text(std::to_string(span.port_a_id));
      append_text(std::to_string(span.port_b_id));
      append_text(std::to_string(span.bundle_id));
      ++count;
    }
    return packed_list(count);
  }

  [[nodiscard]] val span(std::size_t index) const {
    const auto* span = CoreView(*state_).spans().at_index(index);
    if (span == nullptr) {
      throw std::out_of_range("span index is out of range");
    }
    return span_value(*span);
  }

  [[nodiscard]] val span_by_id(const std::string& span_id_text) const {
    const auto* span = CoreView(*state_).spans().find(object_id_of(span_id_text));
    if (span == nullptr) return val::null();
    return span_value(*span);
  }

  [[nodiscard]] val span_layout(const std::string& span_id_text) const {
    const ObjectId span_id = span_id_text.empty() || span_id_text == "0"
                                 ? city::wire::kInvalidObjectId
                                 : static_cast<ObjectId>(std::stoull(span_id_text));
    const city::wire::SpanLayoutView layout = state_->span_layout(span_id);
    if (!layout.has_layout()) {
      return result_value(false, "span layout is missing");
    }
    auto endpoint_value = [](const city::wire::LayoutEndpoint& endpoint) {
      val output = val::object();
      output.set("portId", std::to_string(endpoint.port_id));
      output.set("supportZ", endpoint.support_world.z);
      output.set("endpointZ", endpoint.endpoint_world.z);
      output.set("defaultLowerRequired", endpoint.default_lower_required);
      output.set("lowerRequired", endpoint.lower_required);
      output.set("branchDownOffset", endpoint.branch_down_offset_m);
      return output;
    };
    val output = result_value(true, {});
    output.set("start", endpoint_value(layout.entry->start));
    output.set("end", endpoint_value(layout.entry->end));
    return output;
  }

  [[nodiscard]] std::size_t support_node_count() const {
    return state_->SavedBackboneResult().nodes.size();
  }

  static val support_node_value(const city::wire::SupportNode& node) {
    val output = val::object();
    output.set("id", std::to_string(node.node_id));
    output.set("kind", static_cast<int>(node.support_kind));
    output.set("poleId", std::to_string(node.pole_id));
    output.set("x", node.position.x);
    output.set("y", node.position.y);
    output.set("z", node.position.z);
    return output;
  }

  // Only what changed since the last call: the rows whose pages the edits since
  // then replaced, and the ids that are gone.
  [[nodiscard]] val scene_list_changes() {
    const CoreView view(*state_);
    const city::wire::SavedBackboneGraph& graph = view.backbone();
    const city::wire::BackboneIndex& index = view.backbone_index();
    val out = val::object();

    std::size_t count = 0;
    std::string removed{};
    const auto remove = [&](const std::string& key) { removed.append(key).push_back('\n'); };
    // Each list is copied out: the next one reuses the buffer it is a view of.
    const auto finish = [&](const char* name) {
      val list = packed_list(count);
      list.set("fields", val::global("Float64Array").new_(list["fields"]));
      list.set("removed", removed);
      out.set(name, list);
    };
    const auto begin = [&] {
      count = 0;
      list_fields_.clear();
      list_text_.clear();
      removed.clear();
    };

    begin();
    sent_.poles.for_each_changed(view.poles().items(), [&](const city::wire::Pole& pole) {
      if (view.poles().find(pole.id) == nullptr) remove(std::to_string(pole.id));
    });
    view.poles().items().for_each_changed(sent_.poles, [&](const city::wire::Pole& pole) {
      append_text(std::to_string(pole.id));
      list_fields_.push_back(static_cast<double>(pole.pole_type_id));
      list_fields_.push_back(pole.height_m);
      append_transform(pole.world_transform);
      ++count;
    });
    finish("poles");

    std::map<ObjectId, std::pair<ObjectId, ObjectId>> edges{};
    std::set<ObjectId> nodes{};
    const auto touch_edge = [&](const city::wire::SavedBackboneEdge& edge) {
      edges.insert_or_assign(edge.edge_id, std::pair(edge.node_a, edge.node_b));
      nodes.insert({edge.node_a, edge.node_b});
    };
    const auto touch_line = [&](const city::wire::SavedBackboneEdgeBundle& line) {
      if (const auto* edge = view.backbone_edge(line.edge_id)) touch_edge(*edge);
    };
    const auto touch_node = [&](const city::wire::SavedBackboneNode& node) { nodes.insert(node.node_id); };
    sent_.edges.for_each_changed(graph.edges, touch_edge);
    graph.edges.for_each_changed(sent_.edges, touch_edge);
    sent_.lines.for_each_changed(graph.edge_bundles, touch_line);
    graph.edge_bundles.for_each_changed(sent_.lines, touch_line);
    sent_.nodes.for_each_changed(graph.nodes, touch_node);
    graph.nodes.for_each_changed(sent_.nodes, touch_node);

    const auto bundles_on = [&](ObjectId edge_id) {
      std::set<ObjectId> ids{};
      const auto lines = index.edge_bundles.find(edge_id);
      if (view.backbone_edge(edge_id) == nullptr || lines == index.edge_bundles.end()) return ids;
      for (ObjectId line_id : lines->second) {
        const auto* line = view.backbone_edge_bundle(line_id);
        if (line != nullptr && line->bundle_id != city::wire::kInvalidObjectId) ids.insert(line->bundle_id);
      }
      return ids;
    };

    begin();
    for (ObjectId node_id : nodes) {
      const auto* node = view.backbone_node(node_id);
      const auto on = index.node_edges.find(node_id);
      const bool carries = node != nullptr && on != index.node_edges.end() &&
                           std::ranges::any_of(on->second, [&](ObjectId id) { return !bundles_on(id).empty(); });
      if (!carries) {
        remove(std::to_string(node_id));
        continue;
      }
      append_text(std::to_string(node->node_id));
      append_text(std::to_string(node->pole_id));
      list_fields_.push_back(static_cast<double>(node->support_kind));
      list_fields_.push_back(node->position.x);
      list_fields_.push_back(node->position.y);
      list_fields_.push_back(node->position.z);
      ++count;
    }
    finish("nodes");

    begin();
    for (const auto& [edge_id, ends] : edges) {
      const std::string key = std::to_string(ends.first) + "|" + std::to_string(ends.second);
      const std::set<ObjectId> bundles = bundles_on(edge_id);
      if (bundles.empty() || ends.first == ends.second) {
        remove(key);
        continue;
      }
      append_text(std::to_string(ends.first));
      append_text(std::to_string(ends.second));
      std::string ids{};
      for (ObjectId id : bundles) ids.append(ids.empty() ? "" : ",").append(std::to_string(id));
      append_text(ids);
      ++count;
    }
    finish("edges");

    sent_ = {view.poles().items(), graph.nodes, graph.edges, graph.edge_bundles};
    return out;
  }

  [[nodiscard]] val support_nodes() {
    const std::vector<city::wire::SupportNode> nodes = state_->SavedBackboneResult().nodes;
    list_fields_.clear();
    list_text_.clear();
    for (const city::wire::SupportNode& node : nodes) {
      append_text(std::to_string(node.node_id));
      append_text(std::to_string(node.pole_id));
      list_fields_.push_back(static_cast<double>(node.support_kind));
      list_fields_.push_back(node.position.x);
      list_fields_.push_back(node.position.y);
      list_fields_.push_back(node.position.z);
    }
    return packed_list(nodes.size());
  }

  [[nodiscard]] val support_node(std::size_t index) const {
    const std::vector<city::wire::SupportNode> nodes = state_->SavedBackboneResult().nodes;
    if (index >= nodes.size()) {
      throw std::out_of_range("support node index is out of range");
    }
    return support_node_value(nodes[index]);
  }

  [[nodiscard]] std::size_t backbone_edge_count() const {
    return state_->SavedBackboneEdges().size();
  }

  static val backbone_edge_value(const city::wire::BackboneEdge& edge) {
    val output = val::object();
    output.set("nodeAId", std::to_string(edge.node_a));
    output.set("nodeBId", std::to_string(edge.node_b));
    val bundles = val::array();
    for (std::size_t bundle_index = 0; bundle_index < edge.bundles.size(); ++bundle_index) {
      bundles.set(bundle_index, std::to_string(edge.bundles[bundle_index]));
    }
    output.set("bundleIds", bundles);
    return output;
  }

  [[nodiscard]] val backbone_edges() {
    const std::vector<city::wire::BackboneEdge> edges = state_->SavedBackboneEdges();
    list_fields_.clear();
    list_text_.clear();
    for (const city::wire::BackboneEdge& edge : edges) {
      append_text(std::to_string(edge.node_a));
      append_text(std::to_string(edge.node_b));
      std::string bundles{};
      for (std::size_t index = 0; index < edge.bundles.size(); ++index) {
        if (index != 0) bundles.push_back(',');
        bundles.append(std::to_string(edge.bundles[index]));
      }
      append_text(bundles);
    }
    return packed_list(edges.size());
  }

  [[nodiscard]] val backbone_edge(std::size_t index) const {
    const std::vector<city::wire::BackboneEdge> edges = state_->SavedBackboneEdges();
    if (index >= edges.size()) {
      throw std::out_of_range("backbone edge index is out of range");
    }
    return backbone_edge_value(edges[index]);
  }

  val clear_pole_orientation_override(const std::string& pole_id) {
    const auto result =
        state_->ClearPoleOrientationOverride(static_cast<city::wire::ObjectId>(std::stoull(pole_id)));
    return result_value(result.ok, result.error);
  }

  val clear_span_socket_override(const std::string& span_id, bool is_start_endpoint) {
    const auto result = state_->ClearSpanEndpointSocketOverride(
        static_cast<city::wire::ObjectId>(std::stoull(span_id)), is_start_endpoint);
    return result_value(result.ok, result.error);
  }

  val clear_span_branch_down_override(const std::string& span_id) {
    const auto result = state_->ClearSpanBranchDownOffsetOverride(
        static_cast<city::wire::ObjectId>(std::stoull(span_id)));
    return result_value(result.ok, result.error);
  }

  [[nodiscard]] std::size_t bundle_template_count() const {
    return CoreView(*state_).bundle_templates().size();
  }

  [[nodiscard]] val bundle_template(std::size_t index) const {
    const auto& templates = CoreView(*state_).bundle_templates();
    std::vector<BundleTemplateId> ids{};
    ids.reserve(templates.size());
    for (const auto& [id, bundle_template] : templates) {
      (void)bundle_template;
      ids.push_back(id);
    }
    std::ranges::sort(ids);
    if (index >= ids.size()) {
      throw std::out_of_range("bundle template index is out of range");
    }
    const auto& bundle_template = templates.at(ids[index]);
    val output = val::object();
    output.set("id", static_cast<int>(bundle_template.id));
    output.set("kind", static_cast<int>(bundle_template.kind));
    output.set("category", static_cast<int>(bundle_template.category));
    output.set("name", bundle_template.name);
    output.set("defaultCount", bundle_template.default_count);
    output.set("defaultSpacing", bundle_template.default_spacing_m);
    output.set("fixedCount", bundle_template.count_rule == city::wire::BundleCountRuleKind::kFixed);
    output.set("fixedCountValue", bundle_template.fixed_count);
    output.set("minCount", bundle_template.min_count);
    output.set("maxCount", bundle_template.max_count);
    output.set("cableTemplateId", bundle_template.cable_template_id);
    output.set("relatedPoleTypeId", bundle_template.related_pole_type_id);
    output.set("defaultLayer", static_cast<int>(bundle_template.default_layer));
    output.set("allowMidairNode", bundle_template.allow_midair_node);
    output.set("allowMidairBranch", bundle_template.allow_midair_branch);
    output.set("enableBranchDownOffset", bundle_template.enable_branch_down_offset);
    output.set("branchEndpointOffset", bundle_template.branch_endpoint_offset_m);
    output.set("supportWirePoleBandId", bundle_template.support_wire_pole_band_id);
    output.set("rowFixtureAssemblyId", bundle_template.row_fixture_assembly_id);
    output.set("endpointFixtureAssemblyId", bundle_template.endpoint_fixture_assembly_id);
    const auto& assembly = bundle_template.span_visual_assembly;
    val assembly_output = val::object();
    assembly_output.set("supportPathEnabled", assembly.support_path_enabled);
    assembly_output.set("helixEnabled", assembly.helix_enabled);
    assembly_output.set("helixRadius", assembly.helix_radius_m);
    assembly_output.set("helixClearance", assembly.helix_clearance_m);
    assembly_output.set("endpointTrim", assembly.endpoint_trim_m);
    assembly_output.set("visualMemberCount", assembly.visual_member_count);
    assembly_output.set("visualMemberSpacing", assembly.visual_member_spacing_m);
    output.set("spanVisualAssembly", assembly_output);
    return output;
  }

  val update_bundle_template(const val& input) {
    const BundleTemplateId id = bundle_template_id(property<int>(input, "id"));
    if (id == city::wire::kInvalidBundleTemplateId) {
      return result_value(false, "bundle template id is invalid");
    }
    const auto& templates = CoreView(*state_).bundle_templates();
    const auto it = templates.find(id);
    if (it == templates.end()) {
      return result_value(false, "bundle template is missing");
    }
    auto bundle_template = it->second;
    bundle_template.cable_template_id = property<city::wire::CableTemplateId>(input, "cableTemplateId");
    bundle_template.related_pole_type_id = property<PoleTypeId>(input, "relatedPoleTypeId");
    bundle_template.default_layer = static_cast<SpanLayer>(property<int>(input, "defaultLayer"));
    bundle_template.allow_midair_node = property<bool>(input, "allowMidairNode");
    bundle_template.allow_midair_branch = property<bool>(input, "allowMidairBranch");
    bundle_template.enable_branch_down_offset = property<bool>(input, "enableBranchDownOffset");
    bundle_template.branch_endpoint_offset_m = property<double>(input, "branchEndpointOffset");
    bundle_template.support_wire_pole_band_id = property<int>(input, "supportWirePoleBandId");
    bundle_template.row_fixture_assembly_id =
        property<city::wire::ModelAssemblyTemplateId>(input, "rowFixtureAssemblyId");
    bundle_template.endpoint_fixture_assembly_id =
        property<city::wire::ModelAssemblyTemplateId>(input, "endpointFixtureAssemblyId");
    const val assembly = input["spanVisualAssembly"];
    bundle_template.span_visual_assembly.support_path_enabled =
        property<bool>(assembly, "supportPathEnabled");
    bundle_template.span_visual_assembly.helix_enabled = property<bool>(assembly, "helixEnabled");
    bundle_template.span_visual_assembly.helix_radius_m = property<double>(assembly, "helixRadius");
    bundle_template.span_visual_assembly.helix_clearance_m = property<double>(assembly, "helixClearance");
    bundle_template.span_visual_assembly.endpoint_trim_m = property<double>(assembly, "endpointTrim");
    bundle_template.span_visual_assembly.visual_member_count =
        property<int>(assembly, "visualMemberCount");
    bundle_template.span_visual_assembly.visual_member_spacing_m =
        property<double>(assembly, "visualMemberSpacing");
    const auto updated = state_->UpdateBundleTemplate(bundle_template);
    return result_value(updated.ok, updated.error);
  }

  val apply_related_pole_type(int bundle_template_id) {
    const BundleTemplateId id = ::bundle_template_id(bundle_template_id);
    if (id == city::wire::kInvalidBundleTemplateId) {
      return result_value(false, "bundle template id is invalid");
    }
    const auto updated = state_->ApplyBundleRelatedPoleTypeToExistingPoles(id);
    return result_value(updated.ok, updated.error);
  }

  val resolve_default_bundle_placement(int bundle_template_id, int pole_type_id, int count) const {
    const auto resolved = state_->ResolveDefaultBundlePlacement(
        ::bundle_template_id(bundle_template_id), static_cast<PoleTypeId>(pole_type_id), count);
    val output = result_value(resolved.ok, resolved.error);
    output.set("height", resolved.ok ? resolved.value.height_m : 0.0);
    output.set("offset", resolved.ok ? resolved.value.lateral_m : 0.0);
    output.set("spacing", resolved.ok ? resolved.value.spacing_m : 0.0);
    return output;
  }

  val resolve_route_bundle_variation(const val& rules, double route_seed,
                                     int preferred_side_sign, int pole_type_id) const {
    const city::wire::RouteBundleVariationInput input = variation_input(
        rules, route_seed, preferred_side_sign, pole_type_id);
    const auto resolved = state_->ResolveRouteBundleVariation(input);
    val output = result_value(resolved.ok, resolved.error,
                              resolved.effective_failure_category(), resolved.reason_code);
    val placements = val::array();
    for (std::size_t index = 0; index < resolved.value.size(); ++index) {
      const BackboneBundleSpec& spec = resolved.value[index];
      val placement = val::object();
      placement.set("id", static_cast<double>(spec.placement_key));
      placement.set("bundleTemplateId", static_cast<int>(spec.bundle_template_id));
      placement.set("count", spec.count);
      placement.set("explicit", spec.placement_explicit);
      placement.set("height", spec.height_m);
      placement.set("offset", spec.lateral_m);
      placement.set("spacing", spec.spacing_m);
      placements.set(index, placement);
    }
    output.set("placements", placements);
    return output;
  }

  [[nodiscard]] val backbone_bundle_variation_for_bundle(
      const std::string& bundle_id) const {
    const auto* variation = CoreView(*state_).backbone_bundle_variation_for_bundle(
        static_cast<ObjectId>(std::stoull(bundle_id)));
    return variation_value(variation);
  }

  [[nodiscard]] val backbone_bundle_variation(
      const std::string& variation_id) const {
    const auto* variation = CoreView(*state_).backbone_bundle_variation(
        static_cast<ObjectId>(std::stoull(variation_id)));
    return variation_value(variation);
  }

  val apply_backbone_bundle_variation(const std::string& variation_id,
                                      const val& rules, double route_seed,
                                      int preferred_side_sign, int pole_type_id) {
    const city::wire::RouteBundleVariationInput descriptor = variation_input(
        rules, route_seed, preferred_side_sign, pole_type_id);
    const auto applied = state_->ApplyBackboneBundleVariation(
        static_cast<ObjectId>(std::stoull(variation_id)), descriptor);
    return result_value(applied.ok, applied.error,
                        applied.effective_failure_category(), applied.reason_code);
  }

  val update_backbone_bundle_placement(const std::string& bundle_id, const val& placement) {
    const ObjectId id = static_cast<ObjectId>(std::stoull(bundle_id));
    const auto updated = state_->UpdateBackboneBundlePlacement(
        id,
        property<bool>(placement, "explicit"),
        property<double>(placement, "height"),
        property<double>(placement, "offset"),
        property<double>(placement, "spacing"));
    return result_value(updated.ok, updated.error);
  }

  [[nodiscard]] std::size_t cable_template_count() const {
    return CoreView(*state_).cable_templates().size();
  }

  [[nodiscard]] val cable_template(std::size_t index) const {
    const auto& templates = CoreView(*state_).cable_templates();
    std::vector<city::wire::CableTemplateId> ids{};
    ids.reserve(templates.size());
    for (const auto& [id, cable_template] : templates) {
      (void)cable_template;
      ids.push_back(id);
    }
    std::ranges::sort(ids);
    if (index >= ids.size()) {
      throw std::out_of_range("cable template index is out of range");
    }
    const auto& cable_template = templates.at(ids[index]);
    val output = val::object();
    output.set("id", cable_template.id);
    output.set("name", cable_template.name);
    output.set("outerDiameter", cable_template.outer_diameter_m);
    output.set("connectionSlack", cable_template.connection_slack_m);
    output.set("bendStiffness", cable_template.bend_stiffness);
    output.set("minBendRadius", cable_template.min_bend_radius_m);
    output.set("materialStyle", static_cast<int>(cable_template.material_style));
    output.set("colorRgba", cable_template.color_rgba);
    output.set("sagFactor", cable_template.sag_factor);
    output.set("continuityPolicy", static_cast<int>(cable_template.continuity_policy));
    const auto supplemental = std::ranges::find_if(
        cable_template.supplemental_paths, [](const city::wire::CableSupplementalPathTemplate& path) {
          return path.anchor_mode == city::wire::CableSupplementalPathTemplate::AnchorMode::kCurveOffset &&
                 path.profile_kind == city::wire::CableSupplementalPathTemplate::ProfileKind::kStraightCable;
        });
    const bool has_supplemental = supplemental != cable_template.supplemental_paths.end();
    output.set("supplementalEnabled", has_supplemental);
    output.set("supplementalLateralOffset", has_supplemental ? supplemental->lateral_offset_m : 0.0);
    output.set("supplementalVerticalOffset", has_supplemental ? supplemental->vertical_offset_m : 0.0);
    output.set("supplementalWobbleAmplitude", has_supplemental ? supplemental->wobble_amplitude_m : 0.0);
    output.set("supplementalWobbleWavelength", has_supplemental ? supplemental->wobble_wavelength_m : 0.0);
    output.set("supplementalWobblePhase", has_supplemental ? supplemental->wobble_phase_bias : 0.0);
    output.set("supplementalEndpointEnvelope", has_supplemental ? supplemental->endpoint_envelope_ratio : 0.0);
    return output;
  }

  val update_cable_template(const val& input, const val& preferred_span_ids) {
    const city::wire::CableTemplateId id = property<city::wire::CableTemplateId>(input, "id");
    const auto& templates = CoreView(*state_).cable_templates();
    const auto it = templates.find(id);
    if (it == templates.end()) {
      return result_value(false, "cable template is missing");
    }
    auto cable_template = it->second;
    cable_template.outer_diameter_m = property<double>(input, "outerDiameter");
    cable_template.connection_slack_m = property<double>(input, "connectionSlack");
    cable_template.bend_stiffness = property<double>(input, "bendStiffness");
    cable_template.min_bend_radius_m = property<double>(input, "minBendRadius");
    cable_template.material_style =
        static_cast<city::wire::CableMaterialStyleKind>(property<int>(input, "materialStyle"));
    cable_template.color_rgba = property<std::uint32_t>(input, "colorRgba");
    cable_template.sag_factor = property<double>(input, "sagFactor");
    cable_template.continuity_policy =
        static_cast<city::wire::CableContinuityPolicyHint>(property<int>(input, "continuityPolicy"));

    auto supplemental = std::ranges::find_if(
        cable_template.supplemental_paths, [](const city::wire::CableSupplementalPathTemplate& path) {
          return path.anchor_mode == city::wire::CableSupplementalPathTemplate::AnchorMode::kCurveOffset &&
                 path.profile_kind == city::wire::CableSupplementalPathTemplate::ProfileKind::kStraightCable;
        });
    if (property<bool>(input, "supplementalEnabled")) {
      if (supplemental == cable_template.supplemental_paths.end()) {
        city::wire::CableSupplementalPathTemplate path{};
        path.anchor_mode = city::wire::CableSupplementalPathTemplate::AnchorMode::kCurveOffset;
        path.profile_kind = city::wire::CableSupplementalPathTemplate::ProfileKind::kStraightCable;
        path.interaction_mode = city::wire::AttachmentLineInteractionMode::kAddInternalPath;
        cable_template.supplemental_paths.push_back(path);
        supplemental = std::prev(cable_template.supplemental_paths.end());
      }
      supplemental->lateral_offset_m = property<double>(input, "supplementalLateralOffset");
      supplemental->vertical_offset_m = property<double>(input, "supplementalVerticalOffset");
      supplemental->wobble_amplitude_m = property<double>(input, "supplementalWobbleAmplitude");
      supplemental->wobble_wavelength_m = property<double>(input, "supplementalWobbleWavelength");
      supplemental->wobble_phase_bias = property<double>(input, "supplementalWobblePhase");
      supplemental->endpoint_envelope_ratio = property<double>(input, "supplementalEndpointEnvelope");
    } else if (supplemental != cable_template.supplemental_paths.end()) {
      cable_template.supplemental_paths.erase(supplemental);
    }

    std::vector<city::wire::ObjectId> preferred{};
    const std::size_t preferred_count = preferred_span_ids["length"].as<std::size_t>();
    preferred.reserve(preferred_count);
    for (std::size_t preferred_index = 0; preferred_index < preferred_count; ++preferred_index) {
      preferred.push_back(
          static_cast<city::wire::ObjectId>(std::stoull(preferred_span_ids[preferred_index].as<std::string>())));
    }
    const auto updated = state_->UpdateCableTemplate(cable_template, preferred);
    return result_value(updated.ok, updated.error);
  }

  [[nodiscard]] std::size_t pole_template_count() const {
    return CoreView(*state_).pole_types().size();
  }

  [[nodiscard]] val pole_template(std::size_t index) const {
    const auto& templates = CoreView(*state_).pole_types();
    std::vector<PoleTypeId> ids{};
    ids.reserve(templates.size());
    for (const auto& [id, pole_template] : templates) {
      (void)pole_template;
      ids.push_back(id);
    }
    std::ranges::sort(ids);
    if (index >= ids.size()) {
      throw std::out_of_range("pole template index is out of range");
    }
    const auto& pole_template = templates.at(ids[index]);
    val output = val::object();
    output.set("id", pole_template.id);
    output.set("name", pole_template.name);
    output.set("description", pole_template.description);
    output.set("defaultHeight", pole_template.default_height_m);
    output.set("poleVisualAssemblyId", pole_template.pole_visual_assembly_id);
    val bands = val::array();
    for (std::size_t band_index = 0; band_index < pole_template.port_bands.size(); ++band_index) {
      const auto& band = pole_template.port_bands[band_index];
      val item = val::object();
      item.set("bandId", band.band_id);
      item.set("category", static_cast<int>(band.category));
      item.set("layer", band.layer);
      item.set("side", static_cast<int>(band.side));
      item.set("role", static_cast<int>(band.role));
      item.set("lateralCenter", band.lateral_center_m);
      item.set("lateralMin", band.lateral_min_m);
      item.set("lateralMax", band.lateral_max_m);
      item.set("heightCenter", band.height_center_m);
      item.set("heightMin", band.height_min_m);
      item.set("heightMax", band.height_max_m);
      item.set("priority", band.priority);
      item.set("minSpacing", band.min_spacing_m);
      item.set("allowMultiple", band.allow_multiple);
      item.set("overflowPolicy", static_cast<int>(band.overflow_policy));
      item.set("enabled", band.enabled);
      bands.set(band_index, item);
    }
    output.set("portBands", bands);
    val slots = val::array();
    for (std::size_t slot_index = 0; slot_index < pole_template.anchor_slots.size(); ++slot_index) {
      const auto& slot = pole_template.anchor_slots[slot_index];
      val item = val::object();
      item.set("slotId", slot.slot_id);
      item.set("usage", static_cast<int>(slot.usage));
      item.set("localX", slot.local_position.x);
      item.set("localY", slot.local_position.y);
      item.set("localZ", slot.local_position.z);
      item.set("priority", slot.priority);
      item.set("enabled", slot.enabled);
      slots.set(slot_index, item);
    }
    output.set("anchorSlots", slots);
    return output;
  }

  val update_pole_template(const val& input) {
    const PoleTypeId pole_type_id = property<PoleTypeId>(input, "id");
    const auto existing = CoreView(*state_).pole_types().find(pole_type_id);
    if (existing == CoreView(*state_).pole_types().end()) {
      return result_value(false, "pole template is missing");
    }
    city::wire::PoleTypeDefinition pole_template = existing->second;
    pole_template.id = pole_type_id;
    pole_template.name = property<std::string>(input, "name");
    pole_template.description = property<std::string>(input, "description");
    pole_template.default_height_m = property<double>(input, "defaultHeight");
    pole_template.pole_visual_assembly_id =
        property<city::wire::ModelAssemblyTemplateId>(input, "poleVisualAssemblyId");
    const val bands = input["portBands"];
    const std::size_t band_count = bands["length"].as<std::size_t>();
    pole_template.port_bands.clear();
    pole_template.port_bands.reserve(band_count);
    for (std::size_t band_index = 0; band_index < band_count; ++band_index) {
      const val item = bands[band_index];
      city::wire::PortPlacementBand band{};
      band.band_id = property<int>(item, "bandId");
      band.category = static_cast<city::wire::ConnectionCategory>(property<int>(item, "category"));
      band.layer = property<int>(item, "layer");
      band.side = static_cast<city::wire::SlotSide>(property<int>(item, "side"));
      band.role = static_cast<city::wire::SlotRole>(property<int>(item, "role"));
      band.lateral_center_m = property<double>(item, "lateralCenter");
      band.lateral_min_m = property<double>(item, "lateralMin");
      band.lateral_max_m = property<double>(item, "lateralMax");
      band.height_center_m = property<double>(item, "heightCenter");
      band.height_min_m = property<double>(item, "heightMin");
      band.height_max_m = property<double>(item, "heightMax");
      band.priority = property<int>(item, "priority");
      band.min_spacing_m = property<double>(item, "minSpacing");
      band.allow_multiple = property<bool>(item, "allowMultiple");
      band.overflow_policy =
          static_cast<city::wire::BandOverflowPolicy>(property<int>(item, "overflowPolicy"));
      band.enabled = property<bool>(item, "enabled");
      pole_template.port_bands.push_back(band);
    }
    const val slots = input["anchorSlots"];
    const std::size_t slot_count = slots["length"].as<std::size_t>();
    pole_template.anchor_slots.clear();
    pole_template.anchor_slots.reserve(slot_count);
    for (std::size_t slot_index = 0; slot_index < slot_count; ++slot_index) {
      const val item = slots[slot_index];
      city::wire::AnchorSlotTemplate slot{};
      slot.slot_id = property<int>(item, "slotId");
      slot.usage = static_cast<city::wire::AnchorSupportKind>(property<int>(item, "usage"));
      slot.local_position = {
          property<double>(item, "localX"),
          property<double>(item, "localY"),
          property<double>(item, "localZ"),
      };
      slot.priority = property<int>(item, "priority");
      slot.enabled = property<bool>(item, "enabled");
      pole_template.anchor_slots.push_back(slot);
    }
    const auto updated = state_->UpdatePoleTypeDefinition(pole_template);
    return result_value(updated.ok, updated.error);
  }

  [[nodiscard]] val geometry_settings() const {
    const auto& settings = CoreView(*state_).geometry_settings();
    val output = val::object();
    output.set("curveSamples", settings.curve_samples);
    output.set("sagEnabled", settings.sag_enabled);
    output.set("sagFactor", settings.sag_factor);
    output.set("poleClearance", settings.pole_clearance_m);
    return output;
  }

  val update_geometry_settings(const val& input) {
    city::wire::GeometrySettings settings{};
    settings.curve_samples = property<int>(input, "curveSamples");
    settings.sag_enabled = property<bool>(input, "sagEnabled");
    settings.sag_factor = property<double>(input, "sagFactor");
    settings.pole_clearance_m = property<double>(input, "poleClearance");
    const auto updated = state_->UpdateGeometrySettings(settings, true);
    return result_value(updated.ok, updated.error);
  }

  [[nodiscard]] val layout_settings() const {
    const auto& settings = CoreView(*state_).layout_settings();
    val output = val::object();
    output.set("angleCorrectionEnabled", settings.angle_correction_enabled);
    output.set("cornerThresholdDeg", settings.corner_threshold_deg);
    output.set("minSideScale", settings.min_side_scale);
    output.set("maxSideScale", settings.max_side_scale);
    return output;
  }

  val update_layout_settings(const val& input) {
    city::wire::LayoutSettings settings{};
    settings.angle_correction_enabled = property<bool>(input, "angleCorrectionEnabled");
    settings.corner_threshold_deg = property<double>(input, "cornerThresholdDeg");
    settings.min_side_scale = property<double>(input, "minSideScale");
    settings.max_side_scale = property<double>(input, "maxSideScale");
    const auto updated = state_->UpdateLayoutSettings(settings);
    return result_value(updated.ok, updated.error);
  }

  [[nodiscard]] val visual_settings() const {
    const auto& settings = CoreView(*state_).visual_settings();
    val output = val::object();
    output.set("enableInsulators", settings.enable_insulators);
    output.set("insulatorRadius", settings.insulator_radius_m);
    output.set("insulatorLength", settings.insulator_length_m);
    return output;
  }

  val update_visual_settings(const val& input) {
    city::wire::VisualSettings settings{};
    settings.enable_insulators = property<bool>(input, "enableInsulators");
    settings.insulator_radius_m = property<double>(input, "insulatorRadius");
    settings.insulator_length_m = property<double>(input, "insulatorLength");
    const auto updated = state_->UpdateVisualSettings(settings, true);
    return result_value(updated.ok, updated.error);
  }

  [[nodiscard]] val variation_settings() const {
    const auto& settings = CoreView(*state_).variation_settings();
    val output = val::object();
    output.set("enabled", settings.enabled);
    output.set("globalSeed", static_cast<double>(settings.global_seed));
    output.set("worldCellSize", settings.world_cell_size_m);
    output.set("worldBiasScale", settings.world_bias_scale);
    output.set("flowBiasScale", settings.flow_bias_scale);
    output.set("poleDeltaScale", settings.pole_delta_scale);
    output.set("localJitterScale", settings.local_jitter_scale);
    output.set("sagVariationScale", settings.sag_variation_scale);
    output.set("branchDownOffsetVariationScale",
               settings.branch_down_offset_variation_scale);
    output.set("cableGaugeVariationScale", settings.cable_gauge_variation_scale);
    output.set("sectionSpreadVariationScale", settings.section_spread_variation_scale);
    output.set("sectionTwistVariationScale", settings.section_twist_variation_scale);
    output.set("connectionSlackVariationScale", settings.connection_slack_variation_scale);
    return output;
  }

  val update_variation_settings(const val& input) {
    city::wire::VariationSettings settings{};
    settings.enabled = property<bool>(input, "enabled");
    settings.global_seed = static_cast<std::uint64_t>(property<double>(input, "globalSeed"));
    settings.world_cell_size_m = property<double>(input, "worldCellSize");
    settings.world_bias_scale = property<double>(input, "worldBiasScale");
    settings.flow_bias_scale = property<double>(input, "flowBiasScale");
    settings.pole_delta_scale = property<double>(input, "poleDeltaScale");
    settings.local_jitter_scale = property<double>(input, "localJitterScale");
    settings.sag_variation_scale = property<double>(input, "sagVariationScale");
    settings.branch_down_offset_variation_scale =
        property<double>(input, "branchDownOffsetVariationScale");
    settings.cable_gauge_variation_scale = property<double>(input, "cableGaugeVariationScale");
    settings.section_spread_variation_scale = property<double>(input, "sectionSpreadVariationScale");
    settings.section_twist_variation_scale = property<double>(input, "sectionTwistVariationScale");
    settings.connection_slack_variation_scale = property<double>(input, "connectionSlackVariationScale");
    const auto updated = state_->UpdateVariationSettings(settings, true);
    return result_value(updated.ok, updated.error);
  }

  val apply_pole_tilt(const val& pole_ids, double max_tilt_deg) {
    std::vector<city::wire::ObjectId> ids{};
    const std::size_t count = pole_ids["length"].as<std::size_t>();
    ids.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
      ids.push_back(static_cast<city::wire::ObjectId>(std::stoull(pole_ids[index].as<std::string>())));
    }
    const auto updated = state_->ApplyPoleTilt(ids, max_tilt_deg);
    return result_value(updated.ok, updated.error);
  }

  val reset_span_reference_lengths() {
    const auto updated = state_->ResetAllSpanReferenceLengths(true);
    return result_value(updated.ok, updated.error);
  }

  // Saving as bytes keeps the state out of JavaScript strings: turning 19 MB
  // into a JS string, and that string into JSON, cost more than writing it did.
  val save_state_bytes() {
    save_bytes_.clear();
    const auto saved = state_->SerializeAuthoritative(&save_bytes_);
    if (!saved.ok) save_bytes_.clear();
    return val(emscripten::typed_memory_view(
        save_bytes_.size(), reinterpret_cast<const std::uint8_t*>(save_bytes_.data())));
  }

  val push_undo_snapshot() {
    const auto kept = state_->PushUndoSnapshot();
    return result_value(kept.ok, kept.error);
  }

  void begin_preview_edit() { state_->BeginPreview(); }
  void cancel_preview_edit() { state_->CancelPreview(); }

  val redo_last_edit() {
    const auto redone = state_->RedoLastEdit();
    if (redone.ok) ++travelled_;
    return result_value(redone.ok, redone.error);
  }

  val undo_last_edit() {
    const auto undone = state_->UndoLastEdit();
    if (undone.ok) ++travelled_;
    return result_value(undone.ok, undone.error);
  }

  void drop_undo_snapshot() { state_->DropUndoSnapshot(); }

  void begin_undo_step() { state_->BeginUndoStep(); }
  void end_undo_step() { state_->EndUndoStep(); }

  [[nodiscard]] std::size_t undo_depth() const { return state_->undo_depth(); }

  // The bytes are copied in by one JS memcpy: handing the state over as a
  // JavaScript string cost more than reading it back does.
  val load_state_bytes(const val& bytes) {
    copy_load_bytes(bytes);
    const auto loaded = state_->DeserializeAuthoritative(load_bytes_);
    if (loaded.ok) ++loaded_;
    return result_value(loaded.ok, loaded.error);
  }

  val load_state_bytes_with_models(const val& bytes, const val& input, bool draws_later) {
    copy_load_bytes(bytes);
    CoreState trial = *state_;
    const auto loaded = trial.DeserializeAuthoritative(load_bytes_, draws_later);
    if (!loaded.ok) {
      return result_value(false, loaded.error);
    }
    const auto configured = apply_model_bootstrap(trial, input, ModelBootstrap::Restore);
    if (!configured.ok) {
      return result_value(false, configured.error);
    }
    *state_ = std::move(trial);
    state_->EnableHistory();
    ++loaded_;
    return result_value(true, {});
  }

  // How much is still undrawn after this step.
  val draw_nearest(double x, double y, std::size_t most) {
    const auto drawn = state_->DrawNearest({x, y, 0.0}, most);
    val result = result_value(drawn.ok, drawn.error);
    result.set("left", static_cast<double>(drawn.value));
    return result;
  }

  [[nodiscard]] CoreState& core() { return *state_; }
  [[nodiscard]] const CoreState& core() const { return *state_; }
  [[nodiscard]] const city::web::WiresByPlace& by_place() const {
    by_place_.Follow(city::wire::CoreView(*state_).backbone());
    return by_place_;
  }

  [[nodiscard]] city::roadside::OwnerStep step() const {
    const std::size_t dropped = state_->dropped_steps();
    return {dropped + state_->undo_depth(), dropped, travelled_, loaded_};
  }

private:
  void copy_load_bytes(const val& bytes) {
    const auto size = bytes["length"].as<std::size_t>();
    load_bytes_.assign(size, '\0');
    if (size == 0) return;
    val view = val(emscripten::typed_memory_view(
        size, reinterpret_cast<std::uint8_t*>(load_bytes_.data())));
    view.call<void>("set", bytes);
  }

  [[nodiscard]] static city::wire::RouteBundleVariationInput variation_input(
      const val& rules, double route_seed, int preferred_side_sign,
      int pole_type_id) {
    city::wire::RouteBundleVariationInput input{};
    input.route_seed = static_cast<std::uint64_t>(route_seed);
    input.preferred_side_sign = preferred_side_sign;
    input.pole_type_id = static_cast<PoleTypeId>(pole_type_id);
    const std::size_t rule_count = rules["length"].as<std::size_t>();
    input.rules.reserve(rule_count);
    for (std::size_t index = 0; index < rule_count; ++index) {
      const val item = rules[index];
      city::wire::RandomBackboneBundleRule rule{};
      rule.bundle_template_id = ::bundle_template_id(property<int>(item, "bundleTemplateId"));
      rule.min_instances = property<int>(item, "minInstances");
      rule.max_instances = property<int>(item, "maxInstances");
      rule.conductor_count = property<int>(item, "conductorCount");
      rule.height_min_m = property<double>(item, "heightMin");
      rule.height_max_m = property<double>(item, "heightMax");
      rule.lateral_abs_min_m = property<double>(item, "lateralAbsMin");
      rule.lateral_abs_max_m = property<double>(item, "lateralAbsMax");
      input.rules.push_back(rule);
    }
    return input;
  }

  [[nodiscard]] static val variation_value(
      const city::wire::SavedBackboneBundleVariation* variation) {
    val output = result_value(true, {});
    output.set("found", variation != nullptr);
    if (variation == nullptr) return output;
    output.set("variationId", std::to_string(variation->variation_id));
    output.set("routeSeed", static_cast<double>(variation->descriptor.route_seed));
    output.set("preferredSideSign", variation->descriptor.preferred_side_sign);
    output.set("poleTypeId", static_cast<int>(variation->descriptor.pole_type_id));
    val rules = val::array();
    for (std::size_t index = 0; index < variation->descriptor.rules.size(); ++index) {
      const auto& rule = variation->descriptor.rules[index];
      val item = val::object();
      item.set("bundleTemplateId", static_cast<int>(rule.bundle_template_id));
      item.set("minInstances", rule.min_instances);
      item.set("maxInstances", rule.max_instances);
      item.set("conductorCount", rule.conductor_count);
      item.set("heightMin", rule.height_min_m);
      item.set("heightMax", rule.height_max_m);
      item.set("lateralAbsMin", rule.lateral_abs_min_m);
      item.set("lateralAbsMax", rule.lateral_abs_max_m);
      rules.set(index, item);
    }
    output.set("rules", rules);
    val instances = val::array();
    for (std::size_t index = 0; index < variation->instances.size(); ++index) {
      val item = val::object();
      item.set("placementKey", static_cast<double>(variation->instances[index].placement_key));
      item.set("bundleId", std::to_string(variation->instances[index].bundle_id));
      instances.set(index, item);
    }
    output.set("instances", instances);
    return output;
  }

  std::uint64_t travelled_ = 0;
  std::uint64_t loaded_ = 0;
  std::unique_ptr<CoreState> state_;
  mutable city::web::WiresByPlace by_place_{};
  std::vector<double> sample_buffer_{};
  // Two buffers per list: building an object per item was most of the read.
  std::vector<double> part_fields_{};
  std::string part_text_{};
  std::string removed_text_{};
  std::string removed_model_text_{};
  std::vector<double> model_fields_{};
  std::string model_text_{};
  struct SentLists {
    city::wire::EditRows<city::wire::Pole> poles;
    city::wire::EditRows<city::wire::SavedBackboneNode> nodes;
    city::wire::EditRows<city::wire::SavedBackboneEdge> edges;
    city::wire::EditRows<city::wire::SavedBackboneEdgeBundle> lines;
  };
  SentLists sent_{};
  std::vector<double> list_fields_{};
  std::string list_text_{};
  std::string save_bytes_{};
  std::string load_bytes_{};
};

template <typename Mesh>
[[nodiscard]] val plain_mesh_value(const Mesh& mesh) {
  val value = val::object();
  value.set("vertices", drawn_array(mesh.vertices));
  value.set("normals", drawn_array(mesh.normals));
  value.set("indices", road_number_array(mesh.triangles.data(), mesh.triangles.size()));
  return value;
}

[[nodiscard]] val fence_mesh_value(const city::roadside::Mesh& mesh) {
  val value = plain_mesh_value(mesh);
  value.set("uv0", drawn_array(mesh.surface));
  return value;
}

// Road pieces already handed to the page. An unchanged piece comes back as the
// same object, which is how the page tells what to draw again.
class TerrainStateBinding {
public:
  // One stroke is many edits and one step back.
  void begin_stroke() {
    history_.push_back(field_);
    if (history_.size() > kMostSteps) history_.erase(history_.begin());
  }

  val edit(const val& input) {
    const std::string kind = input["kind"].as<std::string>();
    const city::terrain::Brush brush{input["x"].as<double>(),
                                     input["y"].as<double>(),
                                     input["radiusM"].as<double>()};
    const double height_m = input["heightM"].as<double>();
    const double strength = input["strength"].as<double>();
    if (kind == "raise") return result(field_.Raise(brush, height_m));
    if (kind == "level") return result(field_.Level(brush, height_m, strength));
    if (kind == "smooth") return result(field_.Smooth(brush, strength));
    return result({false, "unknown terrain edit"});
  }

  bool undo() {
    if (history_.empty()) return false;
    field_ = std::move(history_.back());
    history_.pop_back();
    return true;
  }

  void clear() { field_.Clear(); }

  val height_at(double x, double y) const {
    const auto height = field_.HeightAt(x, y);
    return height.has_value() ? val(*height) : val::null();
  }

  val pick(double x, double y, double z, double toward_x, double toward_y,
           double toward_z, double above_m) const {
    const auto hit =
        field_.Pick({x, y, z}, {toward_x, toward_y, toward_z}, above_m);
    if (!hit.has_value()) return val::null();
    val point = val::array();
    point.call<void>("push", hit->x);
    point.call<void>("push", hit->y);
    point.call<void>("push", hit->z);
    return point;
  }

  using Laid = city::road::SharedList<city::road::RoadFootprint>;

  // A tile no edit reached keeps the object the page already drew.
  val tiles(const Laid& laid) {
    val list = val::array();
    if (field_.tiles().empty()) {
      graded_.clear();
      drawn_.clear();
      return list;
    }
    grade(laid);
    std::map<city::terrain::TileKey, Drawn> drawn{};
    for (const auto& [key, tile] : field_.tiles()) {
      Drawn next{};
      next.made_from = tiles_around(key, 1);
      const auto tile_bounds = city::terrain::bounds_of(key);
      for (const auto& road : laid.parts()) {
        const Graded& graded = graded_.at(road.items.get());
        if (city::terrain::overlap(graded.reach, tile_bounds))
          next.footprints.push_back(graded.footprint);
      }
      const auto kept = drawn_.find(key);
      const bool untouched =
          kept != drawn_.end() && kept->second.made_from == next.made_from;
      next.heights = untouched ? kept->second.heights : heights_read_by(key);
      next.value = kept != drawn_.end() &&
                           kept->second.heights == next.heights &&
                           kept->second.footprints == next.footprints
                       ? kept->second.value
                       : tile_value(key, next.footprints);
      list.call<void>("push", next.value);
      drawn.emplace(key, std::move(next));
    }
    drawn_ = std::move(drawn);
    return list;
  }

  std::shared_ptr<const city::terrain::HeightField> ground() const {
    return ground_;
  }

  // The tops of the walls that hold a cut open, along a line on the rim of a
  // road. Empty where there are none.
  std::vector<double> wall_tops(const city::road::RoadFootprint* road,
                                const std::vector<city::roadside::Point>& on_rim) const {
    const auto graded = graded_.find(road);
    if (graded == graded_.end()) return {};
    std::vector<double> tops{};
    bool any = false;
    for (const auto& point : on_rim) {
      const auto top = city::terrain::wall_top_at(field_, *graded->second.footprint,
                                                  {point.x, point.y, point.z});
      tops.push_back(top.value_or(point.z));
      any = any || top.has_value();
    }
    return any ? tops : std::vector<double>{};
  }

  std::string save_state() const { return field_.Save(); }

  val load_state(const std::string& text) {
    const auto loaded = field_.Load(text);
    if (loaded.ok) history_.clear();
    return result(loaded);
  }

private:
  static constexpr std::size_t kMostSteps = 100;

  using Tiles = std::vector<std::shared_ptr<const city::terrain::Tile>>;
  using Footprints =
      std::vector<std::shared_ptr<const city::terrain::GradedFootprint>>;

  struct Graded {
    std::shared_ptr<const city::road::RoadFootprint> road{};
    Tiles made_from{};
    city::terrain::Bounds reach{};
    std::shared_ptr<const city::terrain::GradedFootprint> footprint{};
  };
  struct Drawn {
    Tiles made_from{};
    Footprints footprints{};
    std::vector<double> heights{};
    val value = val::undefined();
  };

  static val result(const city::terrain::EditResult& edited) {
    return result_value(edited.ok, edited.error);
  }

  std::shared_ptr<const city::terrain::Tile>
  tile_at(city::terrain::TileKey key) const {
    const auto found = field_.tiles().find(key);
    return found == field_.tiles().end() ? nullptr : found->second;
  }

  Tiles tiles_around(city::terrain::TileKey key, int reach) const {
    Tiles around{};
    for (int up = -reach; up <= reach; ++up) {
      for (int right = -reach; right <= reach; ++right)
        around.push_back(tile_at({key.first + right, key.second + up}));
    }
    return around;
  }

  // Ground that moved without changing how a road meets it keeps the tiles
  // around that road.
  void grade(const Laid& laid) {
    constexpr double kTileM = city::terrain::kCellM * city::terrain::kTileCells;
    const auto tile_of = [](double at) {
      return static_cast<int>(std::floor(at / kTileM));
    };
    std::unordered_map<const city::road::RoadFootprint*, Graded> graded{};
    for (const auto& part : laid.parts()) {
      const auto& road = part.items;
      Graded next{road};
      const auto kept = graded_.find(road.get());
      if (kept != graded_.end()) next = std::move(kept->second);
      const auto source = next.footprint == nullptr ? terrain_footprint(*road)
                                                    : next.footprint->footprint;
      if (next.footprint == nullptr) next.reach = city::terrain::reach_of(*source);
      Tiles made_from{};
      for (int row = tile_of(next.reach.min_y); row <= tile_of(next.reach.max_y); ++row) {
        for (int column = tile_of(next.reach.min_x); column <= tile_of(next.reach.max_x); ++column)
          made_from.push_back(tile_at({column, row}));
      }
      if (next.footprint == nullptr || next.made_from != made_from) {
        auto footprint = city::terrain::grade_footprint(field_, source);
        if (next.footprint == nullptr || next.footprint->rims != footprint.rims)
          next.footprint = std::make_shared<const city::terrain::GradedFootprint>(
              std::move(footprint));
        next.made_from = std::move(made_from);
      }
      graded.emplace(road.get(), std::move(next));
    }
    graded_ = std::move(graded);
  }

  static std::shared_ptr<const city::terrain::Footprint>
  terrain_footprint(const city::road::RoadFootprint& road) {
    city::terrain::Footprint footprint{};
    for (const auto& piece : road.pieces) {
      city::terrain::Outline outline{};
      for (const auto& point : piece) outline.push_back({point.x, point.y});
      footprint.pieces.push_back(std::move(outline));
    }
    for (const auto& rim : road.rims) {
      std::vector<city::terrain::Point> points{};
      for (const auto& point : rim) points.push_back({point.x, point.y, point.z});
      footprint.rims.push_back(std::move(points));
    }
    footprint.walled = road.walled;
    for (const auto& [a, b, c] : road.ceilings)
      footprint.ceilings.push_back({{{a.x, a.y, a.z}, {b.x, b.y, b.z}, {c.x, c.y, c.z}}});
    return std::make_shared<const city::terrain::Footprint>(std::move(footprint));
  }

  // Shading reads one grid point past the tile on every side.
  std::vector<double> heights_read_by(city::terrain::TileKey key) const {
    constexpr int kCells = city::terrain::kTileCells;
    std::vector<double> heights{};
    for (int row = -1; row <= kCells + 1; ++row) {
      for (int column = -1; column <= kCells + 1; ++column)
        heights.push_back(field_.corner(key.first * kCells + column,
                                        key.second * kCells + row));
    }
    return heights;
  }

  val tile_value(city::terrain::TileKey key, const Footprints& footprints) const {
    const auto surface = city::terrain::derive_tile_surface(field_, key, footprints);
    val value = val::object();
    value.set("column", key.first);
    value.set("row", key.second);
    value.set("ground", plain_mesh_value(surface.ground));
    value.set("walls", plain_mesh_value(surface.walls));
    value.set("grid", road_point_array(surface.grid));
    return value;
  }

  // Shared with whoever reads the ground.
  std::shared_ptr<city::terrain::HeightField> ground_ =
      std::make_shared<city::terrain::HeightField>();
  city::terrain::HeightField& field_ = *ground_;
  std::vector<city::terrain::HeightField> history_{};
  std::map<city::terrain::TileKey, Drawn> drawn_{};
  std::unordered_map<const city::road::RoadFootprint*, Graded> graded_{};
};

// What each part of the road became for the page, kept while the part is.
class RoadPieceValues {
public:
  template <typename List, typename Make>
  void append(const val& to, const List& list, Make make) {
    for (const auto& part : list.parts()) {
      const auto held = held_.find(part.items.get());
      val values = held == held_.end() ? val::array() : held->second.second;
      if (held == held_.end()) {
        for (const auto& item : part) values.call<void>("push", make(item));
      }
      next_.insert_or_assign(part.items.get(), std::pair{std::shared_ptr<const void>(part.items), values});
      to.call<void>("push", values);
    }
  }
  // What was read of a part, or null.
  [[nodiscard]] const val* of(const void* items) const {
    const auto held = held_.find(items);
    return held == held_.end() ? nullptr : &held->second.second;
  }
  void keep_only_used() {
    held_ = std::move(next_);
    next_.clear();
  }

private:
  using Held = std::unordered_map<const void*, std::pair<std::shared_ptr<const void>, val>>;
  Held held_{};
  Held next_{};
};

class RoadStateBinding {
public:
  RoadStateBinding() : state_(std::make_unique<city::road::RoadState>()) {}

  val ground_tiles(TerrainStateBinding& terrain) const {
    return terrain.tiles(state_->derived().footprints);
  }

  // Read after the ground, which decides where walls hold it.
  val fences(const TerrainStateBinding& terrain) {
    const auto& derived = state_->derived();
    std::map<city::roadside::EdgeKey, const city::road::RoadEdge*, EdgeOrder> edges{};
    for (const auto& edge : derived.edges) edges.emplace(edge_key(edge.segment_id, edge.side), &edge);
    std::unordered_map<std::uint64_t, const city::road::RoadFootprint*> of_segment{};
    std::unordered_map<std::uint64_t, const city::road::RoadFootprint*> of_node{};
    for (const auto& footprint : derived.footprints)
      if (footprint.segment_id != 0) of_segment[footprint.segment_id] = &footprint;
      else if (footprint.node_id != 0) of_node[footprint.node_id] = &footprint;

    val list = val::array();
    std::vector<DrawnFence> drawn{};
    const auto draw = [&](std::uint64_t id, city::roadside::FenceKind kind,
                          std::vector<city::roadside::Point> points, std::vector<double> plot_z,
                          const auto& make) {
      const auto kept = std::find_if(drawn_fences_.begin(), drawn_fences_.end(), [&](const DrawnFence& item) {
        return item.id == id && item.kind == kind && item.points == points && item.plot_z == plot_z;
      });
      val value = val::undefined();
      if (kept != drawn_fences_.end()) {
        value = kept->value;
      } else {
        const city::roadside::FenceMesh fence = make();
        value = val::object();
        value.set("block", fence_mesh_value(fence.block));
        value.set("mesh", fence_mesh_value(fence.mesh));
      }
      list.call<void>("push", value);
      drawn.push_back({id, kind, std::move(points), std::move(plot_z), value});
    };
    for (const city::roadside::Fence& fence : roadside_.fences()) {
      const auto edge = edges.find(fence.range.edge);
      if (edge == edges.end()) continue;
      const auto footprint = of_segment.find(fence.range.edge.road);
      city::roadside::EdgeLine line = edge_line(*edge->second);
      line = city::roadside::part_of(line, fence.range);
      if (footprint != of_segment.end()) line.plot_z = terrain.wall_tops(footprint->second, line.points);
      draw(fence.id, fence.kind, line.points, line.plot_z,
           [&] { return city::roadside::derive_fence(fence, line); });
    }
    if (!roadside_.fences().empty()) {
      for (const auto& corner : derived.corner_edges) {
        city::roadside::CornerLine line{edge_key(corner.from.segment_id, corner.from_side), end_of(corner.from),
                                        edge_key(corner.to.segment_id, corner.to_side), end_of(corner.to)};
        const auto kind = city::roadside::corner_fence_kind(roadside_.fences(), line);
        if (!kind.has_value()) continue;
        std::vector<double> along{};
        line.points = every_metre(corner.points, nullptr, along);
        const auto footprint = of_node.find(corner.from.node_id);
        if (footprint != of_node.end()) line.plot_z = terrain.wall_tops(footprint->second, line.points);
        draw(0, *kind, line.points, line.plot_z,
             [&] { return city::roadside::derive_corner_fence(*kind, line); });
      }
    }
    drawn_fences_ = std::move(drawn);
    return list;
  }

  val fence_stretch(double x, double y) const {
    const auto found = edge_near(x, y);
    if (!found.has_value()) return val::null();
    const city::roadside::EdgeLine line = edge_line(*found->first);
    const auto stretch = roadside_.StretchAt(line.key, found->second, line.road_length_m);
    return road_point_array(city::roadside::part_of(line, stretch.range).points);
  }

  // Per sign: where it stands, the way to who reads it, the way out to the
  // plot, the radius of the pole it hangs on or 0, its mouth, its use and the ways its
  // glasses face. On a
  // pole that leans, it is the ground below where the boards hang.
  val signs(WireState& wire) const {
    std::vector<double> values{};
    for (const auto& sign : signs_standing()) {
      double pole_radius_m = 0.0;
      auto at = sign.at;
      const city::wire::CoreView view(wire.core());
      if (const auto* pole = view.poles().find(sign.object)) {
        constexpr double kHangsM = 2.2;
        pole_radius_m = view.pole_radius_at_height_m(*pole, kHangsM);
        const auto up = city::wire::RotateEulerXYZDeg(city::wire::WorldUp(), pole->world_transform.rotation_euler_deg);
        at.x += up.x / up.z * kHangsM;
        at.y += up.y / up.z * kHangsM;
      }
      values.insert(values.end(),
                    {at.x, at.y, at.z, sign.toward.x, sign.toward.y, sign.outward.x, sign.outward.y,
                     pole_radius_m,
                     static_cast<double>(sign.key.mouth.road * 2 + (sign.key.mouth.end == city::roadside::End::kEnd ? 1 : 0)),
                     static_cast<double>(sign.key.use), sign.on_plot ? 1.0 : 0.0});
      for (std::size_t glass = 0; glass < 2; ++glass)
        values.push_back(glass < sign.glasses.size() ? std::atan2(sign.glasses[glass].y, sign.glasses[glass].x)
                                                     : std::numeric_limits<double>::quiet_NaN());
    }
    return road_number_array(values.data(), values.size());
  }

  // The lines something stands on: the meshes of the last scene that show them
  // whole, and those to draw instead. docs/road/operation_semantics.md has the table.
  val broken_lines(WireState& wire) {
    std::vector<city::road::RoundThing> things{};
    const city::wire::CoreView view(wire.core());
    for (const auto& pole : view.poles().items()) {
      const auto& at = pole.world_transform.position;
      things.push_back({{at.x, at.y, at.z}, view.pole_radius_at_height_m(pole, 0.0)});
    }
    for (const auto& sign : signs_standing())
      if (sign.object == 0) things.push_back({{sign.at.x, sign.at.y, sign.at.z}, kSignRules.clearance.radius_m});
    val list = val::array();
    const auto broken = city::road::BreakLinesAround(state_->derived(), std::move(things));
    if (!broken.ok) return list;
    std::map<city::road::PartOwner, std::pair<std::vector<city::road::Mesh>, val>> kept{};
    for (const auto& lines : broken.value) {
      const auto* whole = state_->derived().marking_meshes.of(lines.owner);
      const val* shown = whole == nullptr ? nullptr : values_.of(whole->items.get());
      if (shown == nullptr) continue;
      const auto before = broken_.find(lines.owner);
      val now = val::array();
      if (before != broken_.end() && before->second.first == lines.meshes) now = before->second.second;
      else for (const auto& mesh : lines.meshes) now.call<void>("push", road_mesh_value(mesh));
      kept.emplace(lines.owner, std::pair{lines.meshes, now});
      val item = val::object();
      item.set("whole", *shown);
      item.set("broken", now);
      list.call<void>("push", item);
    }
    broken_ = std::move(kept);
    return list;
  }

  // Where the paving was closed again round what stands in it, a mesh for each
  // segment. A mesh stays the same object while nothing about it has changed.
  val patches(WireState& wire) {
    std::map<city::road::RoadSegmentId, std::vector<city::road::SetThrough>> set{};
    const auto put = [&](std::uint64_t road, const auto& at, double radius_m, std::uint64_t id, double seen) {
      if (auto closed = city::web::closed_round({{at.x, at.y, at.z}, radius_m}, id, seen)) set[road].push_back(*closed);
    };
    const city::wire::CoreView view(wire.core());
    for (const auto& standing : roadside_.standings()) {
      const auto* pole = view.poles().find(standing.object);
      if (pole == nullptr) continue;
      put(standing.edge.road, pole->world_transform.position, view.pole_radius_at_height_m(*pole, 0.0), standing.object, 0.5);
    }
    for (const auto& sign : signs_standing()) {
      if (sign.object != 0 || sign.on_plot) continue;
      const std::uint64_t mouth = sign.key.mouth.road * 2 + (sign.key.mouth.end == city::roadside::End::kEnd ? 1 : 0);
      put(sign.edge.road, sign.at, kSignRules.clearance.radius_m, mouth, 0.7);
    }
    val list = val::array();
    decltype(patched_) kept{};
    for (auto& [road, things] : set) {
      const auto* part = state_->derived().segments.of({city::road::PartOwner::Kind::kSegment, road});
      if (part == nullptr) continue;
      const auto before = patched_.find(road);
      if (before != patched_.end() && before->second.of == part->items && before->second.things == things) {
        kept.insert(*before);
      } else {
        const auto mesh = city::road::PatchesAround(state_->derived(), road, things);
        if (!mesh.ok || mesh.value.marks.empty()) continue;
        kept.emplace(road, Patched{part->items, std::move(things), road_wear_value(mesh.value)});
      }
      list.call<void>("push", kept.at(road).mesh);
    }
    patched_ = std::move(kept);
    return list;
  }

  // From the foot to the top of the sign a click would take down or put back.
  val sign_outline(double x, double y) const {
    const auto found = sign_near(x, y);
    if (!found.has_value()) return val::null();
    constexpr double kTopM = 2.6;
    return road_point_array(std::vector<city::roadside::Point>{found->at, {found->at.x, found->at.y, found->at.z + kTopM}});
  }

  val toggle_sign(double x, double y) {
    const auto found = sign_near(x, y);
    if (!found.has_value())
      return road_result_value(false, "no mouth with a sign is here", city::road::CommitFailureCategory::kInvalidInput);
    const auto& down = roadside_.signs_down();
    const bool shown = std::ranges::find(down, found->key) == down.end();
    const auto result = edit([&] { return roadside_.SetSignShown(found->key, !shown); }, Follows::kNothing);
    return road_result_value(result.ok, result.error, city::road::CommitFailureCategory::kInvalidInput);
  }

  // The stretch of road edge a click would lower, or bring back up.
  val edge_opening(double x, double y, double length_m) const {
    const auto found = edge_near(x, y);
    if (!found.has_value()) return val::null();
    const city::roadside::EdgeLine line = edge_line(*found->first);
    double from_m = found->second - length_m * 0.5;
    double to_m = found->second + length_m * 0.5;
    if (const auto* opening = opening_at(*found->first, found->second)) {
      from_m = opening->from_m;
      to_m = opening->to_m;
    }
    const city::roadside::EdgeRange range{line.key,
                                          {city::roadside::End::kStart, std::max(from_m, 0.0)},
                                          {city::roadside::End::kStart, std::min(to_m, line.road_length_m)}};
    return road_point_array(city::roadside::part_of(line, range).points);
  }

  val toggle_edge_opening(double x, double y, const val& input) {
    const auto found = edge_near(x, y);
    if (!found.has_value())
      return road_result_value(false, "no road edge is here", city::road::CommitFailureCategory::kInvalidInput);
    const auto& edge = *found->first;
    if (const auto* opening = opening_at(edge, found->second)) {
      const auto removed = edit([&] { return state_->RemoveSideOverride({opening->id}); });
      return road_result_value(removed.ok, removed.error, removed.failure_category);
    }
    const auto added = edit([&] {
      return state_->AddSideOverride({edge.segment_id, edge.side, found->second, input["lengthM"].as<double>(),
                                      input["edgeStepM"].as<double>(), input["rampM"].as<double>()});
    });
    return road_result_value(added.ok, added.error, added.failure_category);
  }

  // Where two roads go straight on into each other there is no corner, but the
  // edge of one still goes on as that of the other.
  std::vector<city::road::RoadCornerEdge> corners_and_joints() const {
    const auto& derived = state_->derived();
    std::vector<city::road::RoadCornerEdge> corners{derived.corner_edges.begin(), derived.corner_edges.end()};
    for (const auto& node : state_->graph().nodes) joints_at(node.id, corners);
    return corners;
  }

  // The edges of a sharp corner may meet or cross before it, and leave no edge between them.
  void joints_at(city::road::RoadNodeId node, std::vector<city::road::RoadCornerEdge>& corners) const {
    std::vector<city::road::ApproachKey> ends{};
    for (const auto* segment : state_->graph().segments.referring(node)) {
      if (segment->node_a == node) ends.push_back({node, segment->id, city::road::EndpointRole::kStart});
      if (segment->node_b == node) ends.push_back({node, segment->id, city::road::EndpointRole::kEnd});
    }
    const auto* turned = state_->derived().corner_edges.of({city::road::PartOwner::Kind::kConnection, node});
    if (ends.size() != 2 && turned == nullptr) return;
    std::set<std::tuple<city::road::RoadSegmentId, city::road::EndpointRole, city::road::RoadSide>> joined{};
    if (turned != nullptr) {
      for (const auto& corner : *turned) {
        joined.emplace(corner.from.segment_id, corner.from.endpoint_role, corner.from_side);
        joined.emplace(corner.to.segment_id, corner.to.endpoint_role, corner.to_side);
      }
    }
    const auto tip = [this](const city::road::ApproachKey& key, city::road::RoadSide side) -> std::optional<city::road::Vec3d> {
      for (const auto* edge : edges_of(key.segment_id))
        if (edge->side == side && !edge->points.empty())
          return key.endpoint_role == city::road::EndpointRole::kStart ? edge->points.front() : edge->points.back();
      return std::nullopt;
    };
    for (const auto& from : ends) {
      const auto from_side = from.endpoint_role == city::road::EndpointRole::kEnd ? city::road::RoadSide::kRight
                                                                                  : city::road::RoadSide::kLeft;
      const auto a = tip(from, from_side);
      if (!a.has_value() || joined.contains({from.segment_id, from.endpoint_role, from_side})) continue;
      std::optional<city::road::RoadCornerEdge> nearest{};
      double nearest_m = std::numeric_limits<double>::infinity();
      for (const auto& to : ends) {
        if (&from == &to) continue;
        const auto to_side = to.endpoint_role == city::road::EndpointRole::kEnd ? city::road::RoadSide::kLeft
                                                                                : city::road::RoadSide::kRight;
        const auto b = tip(to, to_side);
        if (!b.has_value() || joined.contains({to.segment_id, to.endpoint_role, to_side})) continue;
        const double off_m = std::hypot(b->x - a->x, b->y - a->y);
        if (off_m >= nearest_m) continue;
        nearest_m = off_m;
        nearest = city::road::RoadCornerEdge{from, from_side, to, to_side, {*a, *b}};
      }
      if (nearest.has_value()) corners.push_back(std::move(*nearest));
    }
  }

  std::vector<const city::road::RoadEdge*> edges_of(city::road::RoadSegmentId segment_id) const {
    std::vector<const city::road::RoadEdge*> edges{};
    if (const auto* part = state_->derived().edges.of({city::road::PartOwner::Kind::kSegment, segment_id}))
      for (const auto& edge : *part) edges.push_back(&edge);
    return edges;
  }

  // Where the land beside the roads near there begins.
  std::vector<std::vector<city::roadside::Point>> land_edges_near(const city::web::Box& box) const {
    std::vector<std::vector<city::roadside::Point>> lines{};
    const auto add = [&lines](const auto& points) {
      auto& line = lines.emplace_back();
      for (const auto& at : points) line.push_back({at.x, at.y, at.z});
    };
    std::set<city::road::RoadNodeId> nodes{};
    for (const auto segment_id : roads_near(box)) {
      for (const auto* edge : edges_of(segment_id)) add(edge->points);
      const auto* segment = state_->graph().segments.find(segment_id);
      nodes.insert({segment->node_a, segment->node_b});
    }
    for (const auto node : nodes) {
      std::vector<city::road::RoadCornerEdge> corners{};
      if (const auto* turned = state_->derived().corner_edges.of({city::road::PartOwner::Kind::kConnection, node}))
        corners.assign(turned->begin(), turned->end());
      joints_at(node, corners);
      for (const auto& corner : corners) add(corner.points);
    }
    return lines;
  }

  std::vector<city::road::RoadSegmentId> roads_near(const city::web::Box& box) const {
    roads_by_place_.Follow(state_->derived());
    return roads_by_place_.SegmentsNear(box);
  }

  // The same for as long as nothing about the roads has changed.
  double roads_version() const { return static_cast<double>(from_roads().version); }

  // The roads as the houses beside them are told of them, in JSON. The other
  // side's TOWN.md says what is in it.
  std::string block_lines() const {
    const auto& derived = state_->derived();
    std::ostringstream out{};
    out << "{\"version\":1";
    const auto rows = [&out](const char* name, const auto& items, const auto& row) {
      out << ",\"" << name << "\":[";
      const char* between = "";
      for (const auto& item : items) {
        out << between;
        row(item);
        between = ",";
      }
      out << ']';
    };
    // To the millimetre, so that nothing is built anew for a rounding error.
    const auto number = [&out](double value) {
      const long long rounded = std::llround(value * 1000.0);
      const unsigned long long parts = rounded < 0 ? -static_cast<unsigned long long>(rounded) : rounded;
      char text[24];
      char* at = std::end(text);
      unsigned long long left = parts;
      // Streams take ten times as long to write a double.
      for (int place = 0; place < 4 || left > 0; ++place) {
        if (place == 3) *--at = '.';
        *--at = static_cast<char>('0' + left % 10);
        left /= 10;
      }
      if (rounded < 0) *--at = '-';
      out.write(at, std::end(text) - at);
    };
    const auto list = [&](const auto& items, const auto& write) {
      out << '[';
      const char* between = "";
      for (const auto& item : items) {
        out << between;
        write(item);
        between = ",";
      }
      out << ']';
    };
    const auto point = [&](const city::road::Vec3d& at) {
      out << '[';
      number(at.x);
      out << ',';
      number(at.y);
      out << ',';
      number(at.z);
      out << ']';
    };
    const auto side_name = [](city::road::RoadSide side) {
      return side == city::road::RoadSide::kLeft ? "\"left\"" : "\"right\"";
    };
    const auto approach = [&](const city::road::ApproachKey& key, city::road::RoadSide side) {
      out << '[' << key.segment_id << (end_of(key) == city::roadside::End::kStart ? ",\"start\"," : ",\"end\",")
          << side_name(side) << ']';
    };
    rows("segments", state_->graph().segments, [&](const city::road::RoadSegment& item) {
      const auto* found = city::road::FindDerivedSegment(derived, item.id);
      double left_m = 0.0;
      double right_m = 0.0;
      for (const auto& boundary : found->sections.front().boundaries) {
        left_m = std::max(left_m, boundary.lateral_m);
        right_m = std::min(right_m, boundary.lateral_m);
      }
      out << "{\"id\":" << item.id << ",\"nodes\":[" << item.node_a << ',' << item.node_b << "],\"width\":";
      number(left_m - right_m);
      out << ",\"on_ground\":" << (item.structure == 0 ? "true}" : "false}");
    });
    rows("edges", derived.edges, [&](const city::road::RoadEdge& item) {
      out << "{\"segment\":" << item.segment_id << ",\"side\":" << side_name(item.side) << ",\"points\":";
      list(item.points, point);
      out << ",\"along\":";
      list(item.segment_distances_m, number);
      out << ",\"pavement\":" << (has_walkway(item.segment_id, item.side, item.segment_distances_m.front()) ? "true}" : "false}");
    });
    rows("corners", corners_and_joints(), [&](const city::road::RoadCornerEdge& item) {
      out << "{\"from\":";
      approach(item.from, item.from_side);
      out << ",\"to\":";
      approach(item.to, item.to_side);
      out << ",\"points\":";
      list(item.points, point);
      out << '}';
    });
    out << '}';
    return out.str();
  }

  // Lowers the edges where houses want them, instead of where they did before.
  val set_house_openings(const val& openings, const val& input) {
    const double ramp_m = input["rampM"].as<double>();
    WaysIn ways{};
    WaysIn lowered{};
    for (unsigned at = 0; at < openings["length"].as<unsigned>(); ++at) {
      const val item = openings[at];
      const double from_m = item[2].as<double>();
      const double to_m = item[3].as<double>();
      const auto segment_id = static_cast<city::road::RoadSegmentId>(item[0].as<double>());
      const auto side = item[1].as<std::string>() == "left" ? city::road::RoadSide::kLeft : city::road::RoadSide::kRight;
      if (item[4].isString() && item[4].as<std::string>() == "people" && has_walkway(segment_id, side, (from_m + to_m) * 0.5))
        continue;
      ways[{segment_id, side}].emplace_back(from_m, to_m);
      if (!item[5].isTrue()) lowered[{segment_id, side}].emplace_back(from_m, to_m);
    }
    ways_in_ = std::move(ways);
    std::vector<city::road::AddSideOverrideRequest> wanted{};
    for (auto& [edge, spans] : lowered) {
      std::ranges::sort(spans);
      for (std::size_t at = 0; at < spans.size();) {
        auto [from_m, to_m] = spans[at];
        // The ramps between two that are closer would overlap.
        while (++at < spans.size() && spans[at].first < to_m + 2.0 * ramp_m) to_m = std::max(to_m, spans[at].second);
        wanted.push_back({edge.first, edge.second, (from_m + to_m) * 0.5, to_m - from_m, input["edgeStepM"].as<double>(), ramp_m});
      }
    }
    // The houses follow the edits of the roads, and are no edit of their own.
    const auto set = state_->SetGeneratedSideOverrides(wanted);
    val result = road_result_value(set.ok, set.error, set.failure_category);
    if (set.ok) result.set("leftOut", static_cast<double>(set.value));
    return result;
  }

  // For each road, side (1 the left), distance along the road, metres on along
  // its edge and `reach_m`: the top of the step its edge makes, the way into the road
  // and along it, and how far the road lies below `reach_m` from there. No
  // number where there is no step.
  val kerb_steps(const val& asked) const {
    const auto wanted = emscripten::convertJSArrayToNumberVector<double>(asked);
    std::vector<double> values{};
    const auto& derived = state_->derived();
    std::unordered_map<city::road::RoadSegmentId, std::array<const city::road::RoadEdge*, 2>> edges{};
    for (const auto& edge : derived.edges) edges[edge.segment_id][edge.side == city::road::RoadSide::kLeft ? 1 : 0] = &edge;
    for (std::size_t at = 0; at + 4 < wanted.size(); at += 5) {
      const auto road = static_cast<city::road::RoadSegmentId>(wanted[at]);
      const auto* segment = city::road::FindDerivedSegment(derived, road);
      const auto found = edges.find(road);
      const auto* edge = found == edges.end() ? nullptr : found->second[wanted[at + 1] > 0.0 ? 1 : 0];
      const auto step = segment == nullptr || edge == nullptr
                            ? std::nullopt
                            : city::web::kerb_step(*segment, *edge, wanted[at + 2], wanted[at + 3], wanted[at + 4]);
      if (step.has_value())
        values.insert(values.end(), {step->top.x, step->top.y, step->top.z, step->inward.x, step->inward.y, step->drop_m});
      else
        values.insert(values.end(), 6, std::numeric_limits<double>::quiet_NaN());
    }
    return val(emscripten::typed_memory_view(values.size(), values.data())).call<val>("slice");
  }

  // The line round what the choice would change.
  val junction_outline(double x, double y, bool one_corner) const {
    const auto found = junction_near(x, y);
    if (found.connection == nullptr) return val::null();
    std::vector<city::roadside::Point> line{};
    const auto append = [&](const city::road::ResolvedJunctionCorner& corner) {
      const auto& edges = state_->derived().corner_edges;
      const auto edge = std::find_if(edges.begin(), edges.end(), [&](const auto& item) {
        return (item.from == corner.first_approach && item.to == corner.second_approach) ||
               (item.to == corner.first_approach && item.from == corner.second_approach);
      });
      if (edge == edges.end()) return;
      std::vector<city::roadside::Point> points{};
      for (const auto& point : edge->points) points.push_back({point.x, point.y, point.z});
      if (!(edge->from == corner.first_approach)) std::ranges::reverse(points);
      line.insert(line.end(), points.begin(), points.end());
    };
    if (one_corner) {
      if (found.corner == nullptr || !found.corner->holds_a_site) return val::null();
      append(*found.corner);
    } else {
      for (const auto& corner : found.connection->junction_corners) append(corner);
      if (!line.empty()) line.push_back(line.front());
    }
    return line.empty() ? val::null() : road_point_array(line);
  }

  val set_junction_priority(double x, double y, const std::string& priority) {
    const auto found = junction_near(x, y);
    if (found.connection == nullptr)
      return road_result_value(false, "no junction is here", city::road::CommitFailureCategory::kInvalidInput);
    auto chosen = city::road::JunctionPriority::kAuto;
    if (priority == "one_road_passes") chosen = city::road::JunctionPriority::kOneRoadPasses;
    if (priority == "all_stop") chosen = city::road::JunctionPriority::kAllStop;
    const auto set = edit([&] { return state_->SetJunctionPriority({found.connection->node_id, chosen, found.approach}); });
    return road_result_value(set.ok, set.error, set.failure_category);
  }

  val set_corner_cut(double x, double y, const std::string& cut) {
    const auto found = junction_near(x, y);
    if (found.corner == nullptr)
      return road_result_value(false, "no corner is here", city::road::CommitFailureCategory::kInvalidInput);
    auto chosen = city::road::CornerCut::kAuto;
    if (cut == "none") chosen = city::road::CornerCut::kNone;
    if (cut == "cut") chosen = city::road::CornerCut::kCut;
    const auto set = edit([&] { return state_->SetCornerCut({found.corner->first_approach, chosen}); });
    return road_result_value(set.ok, set.error, set.failure_category);
  }

  val set_fence(double x, double y, const std::string& kind) {
    const auto found = edge_near(x, y);
    if (!found.has_value())
      return road_result_value(false, "no road edge is here", city::road::CommitFailureCategory::kInvalidInput);
    std::optional<city::roadside::FenceKind> chosen{};
    if (kind == "block") chosen = city::roadside::FenceKind::kBlock;
    if (kind == "block_and_mesh") chosen = city::roadside::FenceKind::kBlockAndMesh;
    const auto& edge = *found->first;
    const auto result = edit([&] {
      return roadside_.SetFenceAt(edge_key(edge.segment_id, edge.side), found->second, chosen, edge.segment_length_m);
    }, Follows::kNothing);
    return road_result_value(result.ok, result.error, city::road::CommitFailureCategory::kInvalidInput);
  }

  // Where a row of poles would stand along the side of the road nearest here,
  // parted where it meets wires already there.
  val pole_row(double x, double y, double spacing_m, const WireState& wire) const {
    const auto refuse = [](const char* why, const char* code) {
      val result = road_result_value(false, why, city::road::CommitFailureCategory::kRequirementConstraint);
      result.set("reasonCode", std::string(code));
      return result;
    };
    const auto start = edge_near(x, y, 12.0);
    if (!start.has_value()) return refuse("no road edge is here", "pole_row_no_road");
    const auto* first = state_->graph().segments.find(start->first->segment_id);
    if (first->structure != 0) return refuse("the road here is carried by a structure", "pole_row_structure");
    const city::web::WiresByPlace& wires = wire.by_place();
    if (has_line(*start->first, wires)) return refuse("this side already has a line", "pole_row_has_line");

    std::vector<Walked> row{{start->first, true}};
    bool open_before = false;
    bool open_after = false;
    walk_on(row, wires, open_after);
    std::ranges::reverse(row);
    for (Walked& step : row) step.forward = !step.forward;
    walk_on(row, wires, open_before);
    std::ranges::reverse(row);
    for (Walked& step : row) step.forward = !step.forward;

    std::vector<city::roadside::RowEdge> edges{};
    for (const Walked& step : row) {
      city::roadside::RowEdge edge{{edge_line(*step.edge), walkway_m(*step.edge), gutter_of(*step.edge, kRoomForPoleM).width_m, 0.0,
                                    ways_in(*step.edge)}, step.forward};
      const auto* here = connection_after(step);
      edge.roads_join_after = here != nullptr && here->approaches.size() > 2;
      edges.push_back(std::move(edge));
    }
    // docs/roadside/architecture.md says where the numbers come from.
    const city::roadside::RowRules rules{kPoleRules.clearance, spacing_m, 2.0, 1.0, 1.5, 8.0, 5.0};
    std::unordered_set<std::uint64_t> on_row{};
    for (const auto& standing : roadside_.standings())
      if (std::ranges::any_of(row, [&](const Walked& step) { return step.edge->segment_id == standing.edge.road; }))
        on_row.insert(standing.object);
    city::web::Box about{};
    for (const Walked& step : row)
      for (const auto& at : step.edge->points) about.take(at);
    about = about.grown(kRowLooksM);
    std::vector<city::roadside::Point> facing{};
    std::vector<city::roadside::Point> others{};
    for (const auto id : wires.SupportsNear(about)) {
      const auto& support = wires.support(id);
      if (support.pole == 0) continue;
      others.push_back(support.at);
      if (on_row.contains(support.pole)) facing.push_back(support.at);
    }
    const auto looking = [](const Walked& step, bool on) {
      const auto& points = step.edge->points;
      const bool to_end = step.forward == on;
      const auto& tip = to_end ? points.back() : points.front();
      const auto& back = to_end ? points[points.size() - 2] : points[1];
      return city::roadside::Point{tip.x - back.x, tip.y - back.y, 0.0};
    };
    const auto from = [](const city::roadside::Point& post, const city::roadside::Point& way) {
      return city::roadside::Point{post.x + way.x, post.y + way.y, post.z};
    };
    const auto lines = lines_in(about, wires);
    const auto holders = holders_in(about, wires);
    const auto land_edges = land_edges_near(about);
    const Grounded grounded = grounded_in(about, wire);
    struct Laid {
      std::vector<city::roadside::RowPart> parts{};
      std::size_t faults = 0;
      bool fed = false;
      std::optional<std::size_t> awaits{};
    };
    const auto lay = [&](const std::optional<city::roadside::Point>& awaited) {
      Laid laid{};
      city::roadside::RowPart whole{
          city::roadside::plan_row(edges, rules, facing, others, awaited), std::nullopt, std::nullopt};
      if (whole.posts.empty()) return laid;
      if (open_before) whole.before = from(whole.posts.front(), looking(row.front(), false));
      if (open_after) whole.after = from(whole.posts.back(), looking(row.back(), true));
      laid.parts = city::roadside::part_where_crossed(std::move(whole), lines);
      for (auto& part : laid.parts) {
        city::roadside::share_posts(part, holders, land_edges, 14.0);
        laid.faults += city::roadside::faults_of(part, holders, land_edges, rules.closest_m);
        laid.fed = laid.fed || fed_from(part.posts.front(), part.before, grounded.carriers, land_edges) ||
                   fed_from(part.posts.back(), part.after, grounded.carriers, land_edges);
      }
      return laid;
    };
    Laid laid = lay(std::nullopt);
    if (laid.parts.empty()) return refuse("the road is too short for a pole", "pole_row_short");
    if (!laid.fed) {
      std::vector<city::roadside::Line> between{};
      for (const auto& part : laid.parts)
        for (std::size_t at = 1; at < part.posts.size(); ++at)
          between.push_back({{0, part.posts[at - 1]}, {0, part.posts[at]}});
      for (const auto& [end, toward] : grounded.ends) {
        const auto join = city::roadside::join_ahead(end, toward, between, {}, land_edges, kPoleJoin);
        if (!join.has_value()) continue;
        Laid again = lay(join->at);
        const auto holds = std::ranges::find_if(again.parts, [&](const auto& part) {
          std::vector<city::roadside::Post> posts{};
          for (const auto& post : part.posts) posts.push_back({posts.size() + 1, post});
          return posts.size() > 1 && fed_from(end, toward, posts, land_edges).has_value();
        });
        if (again.faults > laid.faults || holds == again.parts.end()) continue;
        again.awaits = static_cast<std::size_t>(holds - again.parts.begin());
        again.fed = true;
        laid = std::move(again);
        break;
      }
    }

    val parts = val::array();
    for (std::size_t at = 0; at < laid.parts.size(); ++at) {
      const auto& part = laid.parts[at];
      val item = val::object();
      item.set("awaits", laid.awaits == at);
      item.set("points", road_point_array(part.posts));
      item.set("before", part.before ? road_point_array(std::vector{*part.before}) : val::null());
      item.set("after", part.after ? road_point_array(std::vector{*part.after}) : val::null());
      parts.call<void>("push", item);
    }
    double long_m = 0.0;
    for (const Walked& step : row) long_m += step.edge->segment_distances_m.back() - step.edge->segment_distances_m.front();
    val result = road_result_value(true, "", city::road::CommitFailureCategory::kNone);
    result.set("parts", parts);
    result.set("faults", static_cast<double>(laid.faults));
    result.set("fed", laid.fed);
    val along = val::array();
    for (const Walked& step : row) {
      val edge = val::array();
      edge.set(0, static_cast<double>(step.edge->segment_id));
      edge.set(1, std::string(step.edge->side == city::road::RoadSide::kLeft ? "left" : "right"));
      along.call<void>("push", edge);
    }
    result.set("along", along);
    result.set("roadClass", std::string(road_class_key(state_->graph().layout_templates.find(first->layout_template)->road_class)));
    result.set("blind", !open_before || !open_after);
    result.set("longM", std::abs(long_m));
    return result;
  }

  // What the end of a row would be joined to, as a pick on the wires. `own` are
  // the supports of the row itself, which its other part joins only for want of
  // a line between them. A line is joined part way only if it has all `kinds`
  // that can leave another in the air.
  val pole_row_join(const val& from, const val& toward, const val& own, const val& kinds, const WireState& wire) const {
    const auto point = [](const val& value) {
      return city::roadside::Point{value[0].as<double>(), value[1].as<double>(), value[2].as<double>()};
    };
    const city::wire::CoreView view(wire.core());
    auto templates = emscripten::convertJSArrayToNumberVector<int>(kinds);
    std::erase_if(templates, [&view](const int id) {
      const auto found = view.bundle_templates().find(static_cast<city::wire::BundleTemplateId>(id));
      return found == view.bundle_templates().end() || !found->second.allow_midair_branch;
    });
    const city::web::WiresByPlace& wires = wire.by_place();
    const city::web::Box about = city::web::box_of(std::array{point(from), point(toward)}).grown(kRowLooksM);
    const std::vector<city::roadside::Line> lines = lines_in(about, wires, [&](const auto& line) {
      return std::ranges::all_of(templates, [&](const int id) { return carries(view, line, id); });
    });
    std::vector<city::roadside::Post> holders = holders_in(about, wires);
    std::vector<city::roadside::Post> others = holders;
    const auto row = node_ids(own);
    std::erase_if(others, [&row](const auto& holder) { return row.contains(holder.object); });
    const auto land_edges = land_edges_near(about);
    auto join = city::roadside::join_ahead(point(from), point(toward), lines, others, land_edges, kPoleJoin);
    if (!join.has_value()) join = city::roadside::join_ahead(point(from), point(toward), lines, holders, land_edges, kPoleJoin);
    return join.has_value() ? join_value(*join, lines) : val::null();
  }

  // The way of a line that cannot leave another in the air: along the posts, and
  // from a pole ahead of one of the ends that carries its kind. Null without one,
  // unless the posts await such a line from the side or are the first to have it.
  val pole_row_trunk(const val& posts, const val& before, const val& after, bool awaits, int bundle_template_id, const WireState& wire) const {
    const city::wire::CoreView view(wire.core());
    std::vector<city::roadside::Post> carriers{};
    std::vector<city::roadside::Post> poles{};
    const city::web::WiresByPlace& wires = wire.by_place();
    const auto numbers = emscripten::convertJSArrayToNumberVector<double>(posts);
    city::web::Box about{};
    for (std::size_t at = 0; at + 2 < numbers.size(); at += 3) about.take(city::roadside::Point{numbers[at], numbers[at + 1], 0.0});
    about = about.grown(kRowLooksM);
    const auto carried_here = [&](const auto& line) { return carries(view, line, bundle_template_id); };
    for (const auto id : wires.SupportsNear(about)) {
      const auto& support = wires.support(id);
      if (support.pole == 0) continue;
      poles.push_back({id, support.at});
      if (std::ranges::any_of(wires.LinesAt(id), [&](const auto* line) { return carried_here(*line); })) carriers.push_back(poles.back());
    }
    std::vector<city::roadside::Post> way{};
    for (std::size_t at = 0; at + 2 < numbers.size(); at += 3) {
      const auto found = std::ranges::find_if(poles, [&](const auto& pole) {
        return std::hypot(pole.at.x - numbers[at], pole.at.y - numbers[at + 1]) < 0.05;
      });
      if (found == poles.end()) return val::null();
      way.push_back(*found);
    }
    if (way.empty()) return val::null();
    const auto first_of_kind = [&] {
      return !wires.AnyLine([&](const auto& line) {
        return carried_here(line) && (wires.support(line.a).pole != 0 || wires.support(line.b).pole != 0);
      });
    };
    const bool carried = std::ranges::find(carriers, way.front()) != carriers.end();
    std::erase_if(carriers, [&way](const auto& post) { return std::ranges::find(way, post) != way.end(); });
    const auto land_edges = land_edges_near(about);
    const auto feeder = [&](const city::roadside::Post& end, const val& toward) -> std::optional<city::roadside::Post> {
      if (toward.isNull()) return std::nullopt;
      return fed_from(end.at, city::roadside::Point{toward[0].as<double>(), toward[1].as<double>(), toward[2].as<double>()},
                      carriers, land_edges);
    };
    auto first = feeder(way.front(), before);
    auto last = feeder(way.back(), after);
    if (first.has_value() && last.has_value()) {
      // Fed from both ends it would close a ring, and be let go at a pole it runs straight through.
      const auto turn = [](const city::roadside::Post& from, const val& toward, const city::roadside::Post& to) {
        const double ax = toward[0].as<double>() - from.at.x;
        const double ay = toward[1].as<double>() - from.at.y;
        const double bx = to.at.x - from.at.x;
        const double by = to.at.y - from.at.y;
        return std::abs(std::atan2(ax * by - ay * bx, ax * bx + ay * by));
      };
      (turn(way.front(), before, *first) <= turn(way.back(), after, *last) ? last : first).reset();
    }
    if (!first.has_value() && !last.has_value() && !(way.size() > 1 && (awaits || first_of_kind()))) return val::null();
    if (first.has_value()) way.insert(way.begin(), *first);
    if (last.has_value()) way.push_back(*last);
    std::vector<city::roadside::Point> points{};
    val nodes = val::array();
    for (const auto& post : way) {
      points.push_back(post.at);
      nodes.call<void>("push", std::to_string(post.object));
    }
    val result = val::object();
    result.set("points", road_point_array(points));
    result.set("nodeIds", nodes);
    result.set("carried", carried);
    return result;
  }

  // The lines that used to end at a mouth and can now reach the row just put up.
  val pole_row_tails(const val& new_nodes, const WireState& wire) const {
    const auto fresh = node_ids(new_nodes);
    const city::web::WiresByPlace& wires = wire.by_place();
    city::web::Box about{};
    for (const auto id : fresh)
      if (!wires.LinesAt(id).empty()) about.take(wires.support(id).at);
    about = about.grown(kRowLooksM);
    std::vector<city::roadside::Line> row{};
    for (const auto& line : lines_in(about, wires))
      if (fresh.contains(line.a.object) && fresh.contains(line.b.object)) row.push_back(line);
    val tails = val::array();
    for (const auto id : wires.SupportsNear(about)) {
      const auto held = wires.LinesAt(id);
      if (held.size() != 1 || fresh.contains(id) || !at_a_mouth(wires.support(id).pole)) continue;
      const auto& only = *held.front();
      const city::roadside::Point end = wires.support(id).at;
      const city::roadside::Point other = wires.support(only.a == id ? only.b : only.a).at;
      const city::roadside::Point toward{2.0 * end.x - other.x, 2.0 * end.y - other.y, end.z};
      const auto join = city::roadside::join_ahead(end, toward, row, {}, {}, kPoleJoin);
      if (!join.has_value()) continue;
      val item = val::object();
      item.set("nodeId", std::to_string(id));
      item.set("from", road_point_array(std::vector{end}));
      item.set("toward", road_point_array(std::vector{toward}));
      val bundles = val::array();
      for (const auto bundle : std::set(only.bundles.begin(), only.bundles.end())) bundles.call<void>("push", std::to_string(bundle));
      item.set("bundleIds", bundles);
      tails.call<void>("push", item);
    }
    return tails;
  }

  std::vector<city::wire::PoleSurroundings> pole_surroundings(const WireState& wire) const {
    constexpr double kByMouthM = 8.0;
    std::unordered_set<std::uint64_t> signed_poles{};
    for (const auto& sign : signs_standing()) signed_poles.insert(sign.object);
    std::set<std::pair<std::uint64_t, city::roadside::End>> mouths{};
    for (const auto& connection : state_->derived().connections)
      if (connection.approaches.size() > 2)
        for (const auto& approach : connection.approaches) mouths.emplace(approach.key.segment_id, end_of(approach.key));
    const city::wire::CoreView view(wire.core());
    using Known = std::tuple<city::road::RoadClass, double, bool, bool>;
    std::map<Known, std::map<city::wire::ModelAssemblyTemplateId, double>> known{};
    std::vector<city::wire::PoleSurroundings> all{};
    for (const auto& standing : roadside_.standings()) {
      const auto* segment = state_->graph().segments.find(standing.edge.road);
      const auto* section = segment == nullptr ? nullptr : state_->graph().layout_templates.find(segment->layout_template);
      if (section == nullptr) continue;
      city::web::PolePlace place{section->road_class};
      for (const auto& strip : section->strips) place.road_width_m += strip.width_m;
      place.by_a_mouth = standing.at.value_m < kByMouthM && mouths.contains({standing.edge.road, standing.at.from});
      place.carries_a_sign = signed_poles.contains(standing.object);
      const auto [shares, fresh] = known.try_emplace({place.road, place.road_width_m, place.by_a_mouth, place.carries_a_sign});
      if (fresh) shares->second = city::web::device_shares_at(place, view);
      all.push_back({standing.object, shares->second});
    }
    return all;
  }

  // Sets new poles beside the roads, takes along those whose road has moved, and
  // hangs on them what suits the street. Whether any pole changed.
  bool settle_poles(WireState& wire) {
    if (wire.core().previewing()) return false;
    const auto standing = [&wire] {
      std::vector<city::roadside::Post> posts{};
      for (const auto& pole : city::wire::CoreView(wire.core()).poles().items()) {
        const auto& at = pole.world_transform.position;
        posts.push_back({pole.id, {at.x, at.y, at.z}});
      }
      return posts;
    };
    const FromRoads& roads = from_roads();
    if (!roads.edges_with_room) roads.edges_with_room = post_edges(kRoomForPoleM);
    std::vector<city::wire::PoleMove> moves{};
    for (const auto& post : posts_.Settle(roadside_, wire.step(), standing(), *roads.edges_with_room, kPoleRules))
      moves.push_back({post.object, {post.at.x, post.at.y, post.at.z}});
    const bool moved = !moves.empty() && !wire.core().CarryPoles(moves).value.empty();
    posts_.Keep(roadside_, standing());
    const auto dressed = wire.core().SetPoleSurroundings(pole_surroundings(wire));
    return moved || !dressed.value.empty();
  }

  void use_ground(const TerrainStateBinding& terrain) {
    ground_ = terrain.ground();
    read_ground();
  }

  val fit_to_ground() {
    city::road::FitToGroundRequest request{};
    for (const auto& segment : state_->graph().segments)
      request.segment_ids.push_back(segment.id);
    const auto result = state_->FitToGround(std::move(request));
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  val set_segment_structure(std::uint64_t segment_id, const val& structure) {
    const auto known = structure_in(*state_, structure);
    if (!known.ok) return road_result_value(false, known.error, known.failure_category);
    const auto result = edit([&] { return state_->SetSegmentStructure({{segment_id}, known.value}); });
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  // Null for what is to follow from the place.
  val set_segment_condition(std::uint64_t segment_id, const val& laid_years, const val& dirt) {
    const auto given = [](const val& value) {
      return value.isNull() ? std::nullopt : std::optional<double>(value.as<double>());
    };
    const auto result = edit([&] {
      return state_->SetSegmentCondition({{segment_id}, {given(laid_years), given(dirt)}});
    });
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  // Registers one cross section and reports the ID Core assigned. The caller
  // never chooses the ID.
  val add_section_template(const val& input) {
    city::road::RoadLayoutTemplate section{};
    const val alignment_offset = input["alignmentOffsetFromLeftM"];
    if (alignment_offset.isUndefined() || alignment_offset.isNull()) {
      return road_result_value(false, "road layout alignment offset is required",
                               city::road::CommitFailureCategory::kInvalidInput);
    }
    section.alignment_offset_from_left_m = alignment_offset.as<double>();
    const val class_key = input["roadClass"];
    const auto road_class = class_key.isString()
                                ? road_class_value(class_key.as<std::string>())
                                : std::nullopt;
    if (!road_class.has_value()) {
      return road_result_value(false, "road layout class is missing or unknown",
                               city::road::CommitFailureCategory::kInvalidInput);
    }
    section.road_class = *road_class;
    const val paint = input["junctionPaint"];
    const auto stop_style =
        road_marking_style_id(paint["stopLineStyle"].as<std::string>());
    const auto crosswalk_style =
        road_marking_style_id(paint["crosswalkStyle"].as<std::string>());
    if (!stop_style.has_value() || !crosswalk_style.has_value()) {
      return road_result_value(false, "unknown road junction paint",
                               city::road::CommitFailureCategory::kInvalidInput);
    }
    section.junction_paint = city::road::JunctionPaint{
        *stop_style,
        *crosswalk_style,
        paint["stopLineWidthM"].as<double>(),
        paint["stopLineFromMouthM"].as<double>(),
        paint["stopLineBeforeCrosswalkM"].as<double>(),
        paint["crosswalkFromMouthM"].as<double>(),
        paint["crosswalkDepthM"].as<double>(),
        paint["stripeWidthM"].as<double>(),
        paint["stripeGapM"].as<double>()};
    const val strips = input["strips"];
    const auto strip_count = strips["length"].as<unsigned>();
    for (unsigned index = 0; index < strip_count; ++index) {
      const val item = strips[index];
      const auto function = road_strip_function(item["function"].as<std::string>());
      const auto style = road_surface_style_id(item["surfaceStyle"].as<std::string>());
      if (!function.has_value() || !style.has_value()) {
        return road_result_value(false, "unknown road strip function or surface style",
                                 city::road::CommitFailureCategory::kInvalidInput);
      }
      city::road::RoadLayoutStrip strip{};
      strip.id = item["id"].as<city::road::RoadLayoutStripId>();
      strip.function = *function;
      strip.width_m = item["widthM"].as<double>();
      strip.cross_slope = item["crossSlope"].as<double>();
      strip.style_id = *style;
      section.strips.push_back(strip);
    }
    const val lanes = input["laneBands"];
    const auto lane_count = lanes["length"].as<unsigned>();
    for (unsigned index = 0; index < lane_count; ++index) {
      const val item = lanes[index];
      section.lane_bands.push_back(city::road::LaneBand{
          item["id"].as<city::road::LaneId>(),
          item["stripId"].as<city::road::RoadLayoutStripId>(),
          item["lateralStartM"].as<double>(),
          item["lateralEndM"].as<double>(),
          road_lane_direction(item["direction"].as<int>())});
    }
    const val boundaries = input["boundaries"];
    const auto boundary_count = boundaries["length"].as<unsigned>();
    for (unsigned index = 0; index < boundary_count; ++index) {
      const val item = boundaries[index];
      const auto role = road_boundary_role(item["role"].as<std::string>());
      if (!role.has_value()) {
        return road_result_value(false, "unknown road boundary role",
                                 city::road::CommitFailureCategory::kInvalidInput);
      }
      city::road::BoundaryProfile boundary{};
      boundary.boundary_id = item["id"].as<city::road::BoundaryId>();
      boundary.role = *role;
      const val contour = item["profile"];
      const auto point_count = contour["length"].as<unsigned>();
      for (unsigned point = 0; point < point_count; ++point) {
        const val entry = contour[point];
        boundary.contour.push_back(city::road::ProfilePoint{
            entry["lateralM"].as<double>(), entry["heightM"].as<double>()});
        if (point + 1 == point_count) break;
        const auto face = road_surface_style_id(entry["faceStyle"].as<std::string>());
        if (!face.has_value()) {
          return road_result_value(false, "unknown road boundary face style",
                                   city::road::CommitFailureCategory::kInvalidInput);
        }
        boundary.segment_styles.push_back(*face);
      }
      const val marking = item["marking"];
      if (!marking.isUndefined() && !marking.isNull()) {
        const auto policy = road_marking_policy(marking);
        if (!policy.has_value()) {
          return road_result_value(false, "unknown road marking role, style or placement",
                                   city::road::CommitFailureCategory::kInvalidInput);
        }
        boundary.marking = *policy;
      }
      section.boundaries.push_back(boundary);
    }
    const auto result = state_->AddRoadLayoutTemplate(
        city::road::AddRoadLayoutTemplateRequest{std::move(section)});
    val output = road_result_value(result.ok, result.error, result.failure_category);
    if (result.ok) {
      output.set("roadLayoutTemplateId", static_cast<double>(result.value));
    }
    return output;
  }

  val add_lane(const val& input) {
    const auto divider = road_marking_policy(input["divider"]);
    if (!divider.has_value()) {
      return road_result_value(false, "unknown line beside the added lane",
                               city::road::CommitFailureCategory::kInvalidInput);
    }
    const auto result = edit([&] { return state_->AddLane(
        city::road::AddLaneRequest{
            input["corridorId"].as<city::road::RoadCorridorId>(),
            road_lane_direction(input["direction"].as<int>()),
            road_side_value(input),
            city::road::SegmentPosition{
                input["startSegmentId"].as<city::road::RoadSegmentId>(),
                input["startT"].as<double>()},
            city::road::SegmentPosition{
                input["completeSegmentId"].as<city::road::RoadSegmentId>(),
                input["completeT"].as<double>()},
            input["laneWidthM"].as<double>(), *divider}); });
    val output = road_result_value(result.ok, result.error, result.failure_category,
                                   result.reason_code);
    if (result.ok) output.set("laneId", static_cast<double>(result.value));
    return output;
  }

  val end_lane(const val& input) {
    const auto result = edit([&] { return state_->EndLane(
        city::road::EndLaneRequest{
            input["corridorId"].as<city::road::RoadCorridorId>(),
            road_lane_direction(input["direction"].as<int>()),
            road_side_value(input),
            city::road::SegmentPosition{
                input["startSegmentId"].as<city::road::RoadSegmentId>(),
                input["startT"].as<double>()},
            city::road::SegmentPosition{
                input["completeSegmentId"].as<city::road::RoadSegmentId>(),
                input["completeT"].as<double>()}}); });
    val output = road_result_value(result.ok, result.error, result.failure_category,
                                   result.reason_code);
    if (result.ok) output.set("laneId", static_cast<double>(result.value));
    return output;
  }

  val add_segment(const val& input) {
    const auto result = edit([&] { return add_segment_to(*state_, input); });
    val output = road_result_value(result.ok, result.error, result.failure_category);
    if (result.ok) {
      output.set("segmentId", static_cast<double>(result.value));
      const city::road::RoadCorridor* corridor =
          city::road::FindCorridorForSegment(state_->graph(), result.value);
      // The road ends with its last piece when it was cut where it crossed others.
      const city::road::RoadSegment* last =
          corridor == nullptr ? nullptr
                              : state_->graph().segments.find(corridor->segments.back().segment_id);
      output.set("endNodeId", static_cast<double>(last == nullptr ? 0 : last->node_b));
      const bool open_end =
          last != nullptr && state_->graph().segments.referring(last->node_b).size() == 1;
      output.set("corridorId", static_cast<double>(open_end ? corridor->id : 0));
    }
    return output;
  }

  // The guide the draw tool shows before committing. Core owns the curve rule so
  // the guide cannot disagree with the road the same points produce.
  val preview_interval(const val& input) const {
    const city::road::Vec2d start{input["startX"].as<double>(), input["startY"].as<double>()};
    const city::road::Vec2d end{input["endX"].as<double>(), input["endY"].as<double>()};
    const auto corridor_id = input["extensionCorridorId"].isUndefined()
                                 ? city::road::RoadCorridorId{0}
                                 : input["extensionCorridorId"].as<city::road::RoadCorridorId>();
    const auto endpoint_node_id = input["startNodeId"].isUndefined()
                                      ? city::road::RoadNodeId{0}
                                      : input["startNodeId"].as<city::road::RoadNodeId>();
    const std::optional<city::road::SegmentShapeIntent> intent = road_shape_intent(input);
    const city::road::Path path = city::road::PreviewDrawnInterval(
        state_->graph(), corridor_id, endpoint_node_id, start, end,
        intent.value_or(city::road::SegmentShapeIntent::kCurve));
    val output = val::object();
    const city::road::BezierSpan& span = path.spans.front();
    output.set("startX", span.p0.x);
    output.set("startY", span.p0.y);
    output.set("handleAX", span.p1.x);
    output.set("handleAY", span.p1.y);
    output.set("handleBX", span.p2.x);
    output.set("handleBY", span.p2.y);
    output.set("endX", span.p3.x);
    output.set("endY", span.p3.y);
    return output;
  }

  val preview_segment(const val& input) const {
    city::road::RoadState trial = *state_;
    const auto added = add_segment_to(trial, input);
    val result = road_result_value(added.ok, added.error, added.failure_category);
    val meshes = val::array();
    if (added.ok) {
      for (const auto& mesh : trial.derived().segment_meshes) {
        if (mesh.owner_segment_id == added.value) meshes.call<void>("push", road_mesh_value(mesh));
      }
    }
    result.set("meshes", meshes);
    return result;
  }

  val set_run_shapes(const val& input) {
    std::vector<StyledRunShape> shapes{};
    const auto count = input["length"].as<unsigned>();
    for (unsigned index = 0; index < count; ++index) {
      const val item = input[index];
      const auto style = road_surface_style_id(item["material"].as<std::string>());
      StyledRunShape next{};
      next.shape.length_m = item["lengthM"].as<double>();
      next.shape.rounding_m = item["roundingM"].as<double>();
      const val contour = item["contour"];
      for (unsigned point = 0; point < contour["length"].as<unsigned>(); ++point)
        next.shape.contour.push_back({contour[point]["lateralM"].as<double>(), contour[point]["heightM"].as<double>()});
      const auto points = [&item](const char* key) {
        const auto numbers = emscripten::convertJSArrayToNumberVector<double>(item[key]);
        std::vector<city::road::Vec3d> list{};
        for (std::size_t at = 0; at + 2 < numbers.size(); at += 3)
          list.push_back({numbers[at], numbers[at + 1], numbers[at + 2]});
        return list;
      };
      next.shape.vertices = points("vertices");
      next.shape.normals = points("normals");
      const auto uv0 = emscripten::convertJSArrayToNumberVector<double>(item["uv0"]);
      for (std::size_t at = 0; at + 1 < uv0.size(); at += 2) next.shape.uv0.push_back({uv0[at], uv0[at + 1]});
      next.shape.indices = emscripten::convertJSArrayToNumberVector<std::uint32_t>(item["indices"]);
      if (!style.has_value() || !city::road::IsRunShape(next.shape))
        return road_result_value(false, "road shape is not usable: " + item["name"].as<std::string>(),
                                 city::road::CommitFailureCategory::kInvalidInput);
      next.style = city::road::RenderStyleFromSurface(*style);
      shapes.push_back(std::move(next));
    }
    run_shapes_ = std::move(shapes);
    values_ = {};
    return road_result_value(true, {});
  }

  val scene() {
    const auto& graph = state_->graph();
    const auto& derived = state_->derived();
    val nodes = val::array();
    std::unordered_map<city::road::RoadNodeId,
                       std::pair<std::size_t, city::road::RoadCorridorId>>
        node_incidence{};
    for (const auto& segment : graph.segments) {
      for (const city::road::RoadNodeId node_id :
           std::array<city::road::RoadNodeId, 2>{segment.node_a,
                                                 segment.node_b}) {
        auto& incidence = node_incidence[node_id];
        ++incidence.first;
      }
    }
    for (const city::road::RoadCorridor& corridor : graph.corridors) {
      if (corridor.segments.empty()) continue;
      const city::road::DirectedSegmentRef& last =
          corridor.segments.back();
      const auto* segment = graph.segments.find(last.segment_id);
      if (segment == nullptr) continue;
      const city::road::RoadNodeId end =
          last.reversed ? segment->node_a : segment->node_b;
      node_incidence[end].second = corridor.id;
    }
    for (const auto& node : graph.nodes) {
      val item = val::object();
      item.set("id", static_cast<double>(node.id));
      item.set("x", node.position.x);
      item.set("y", node.position.y);
      item.set("z", node.elevation_m);
      const auto incidence = node_incidence.find(node.id);
      item.set("extensionCorridorId",
               static_cast<double>(incidence != node_incidence.end() &&
                                            incidence->second.first == 1
                                        ? incidence->second.second
                                        : city::road::RoadCorridorId{0}));
      nodes.call<void>("push", item);
    }
    val centerline_segments = val::array();
    const auto centerline_pieces = [&graph](const city::road::DerivedSegment& derived_segment) {
      val pieces = val::array();
      const city::road::Path* alignment = &derived_segment.alignment;
      const city::road::RoadSegment& segment = *graph.segments.find(derived_segment.id);
      double pick_half_width_m = 3.0;
      const auto* section = graph.layout_templates.find(segment.layout_template);
      if (section != nullptr) {
        double width_m = 0.0;
        for (const city::road::RoadLayoutStrip& strip : section->strips) {
          width_m += strip.width_m;
        }
        if (std::isfinite(width_m) && width_m > 0.0) {
          pick_half_width_m = width_m * 0.5;
        }
      }
      const double total = derived_segment.length_m;
      const auto elevation_at_distance = [&derived_segment](double distance_m) {
        return city::road::EvaluateElevation(derived_segment, distance_m);
      };
      const bool one_grade = std::all_of(
          derived_segment.vertical.pieces.begin(), derived_segment.vertical.pieces.end(),
          [&derived_segment](const city::road::GradePiece& grade_piece) {
            return grade_piece.grade_rate == 0.0 &&
                   grade_piece.grade == derived_segment.vertical.pieces.front().grade;
          });
      const int piece_count = alignment->spans.size() == 1 &&
                                      city::road::IsLinearSpan(alignment->spans.front()) &&
                                      one_grade
                                  ? 1
                                  : std::max(2, static_cast<int>(std::ceil(total / 2.0)));
      for (int piece = 0; piece < piece_count; ++piece) {
        const double start_distance = total * piece / piece_count;
        const double end_distance = total * (piece + 1) / piece_count;
        const city::road::Vec2d start = city::road::EvaluatePath(*alignment, start_distance).value;
        const city::road::Vec2d end = city::road::EvaluatePath(*alignment, end_distance).value;
        val item = val::object();
        item.set("id", static_cast<double>(segment.id));
        item.set("startX", start.x);
        item.set("startY", start.y);
        item.set("startZ", elevation_at_distance(start_distance));
        item.set("endX", end.x);
        item.set("endY", end.y);
        item.set("endZ", elevation_at_distance(end_distance));
        item.set("startSegmentDistanceM", start_distance);
        item.set("endSegmentDistanceM", end_distance);
        item.set("pickHalfWidthM", pick_half_width_m);
        pieces.call<void>("push", item);
      }
      return pieces;
    };
    values_.append(centerline_segments, derived.segments, centerline_pieces);
    centerline_segments = centerline_segments.call<val>("flat", 2);
    val lane_paths = val::array();
    const auto lane_path_value = [&graph](const city::road::DerivedSegmentLanePath& lane) {
      val item = val::object();
      item.set("segmentId", static_cast<double>(lane.segment_id));
      item.set("laneId", static_cast<double>(lane.lane_id));
      item.set("direction", lane.direction == city::road::LaneTravelDirection::kAgainstSegment ? 1 : 0);
      item.set("startRoadLayoutTemplateId", static_cast<double>(lane.start_template_id));
      item.set("endRoadLayoutTemplateId", static_cast<double>(lane.end_template_id));
      item.set("startSegmentDistanceM", lane.start_segment_distance_m);
      item.set("endSegmentDistanceM", lane.end_segment_distance_m);
      const city::road::RoadSegment& segment = *graph.segments.find(lane.segment_id);
      item.set("nodeAId", static_cast<double>(segment.node_a));
      item.set("nodeBId", static_cast<double>(segment.node_b));
      val points = val::array();
      for (const auto& point : lane.points) {
        points.call<void>("push", point.x);
        points.call<void>("push", point.y);
        points.call<void>("push", point.z);
      }
      item.set("points", points);
      return item;
    };
    values_.append(lane_paths, derived.segment_lane_paths, lane_path_value);
    lane_paths = lane_paths.call<val>("flat");
    val layout_templates = val::array();
    for (const auto& section : graph.layout_templates) {
      val item = val::object();
      item.set("id", static_cast<double>(section.id));
      item.set("alignmentOffsetFromLeftM", section.alignment_offset_from_left_m);
      item.set("roadClass", std::string(road_class_key(section.road_class)));
      double sidewalk_width = 0.0;
      double lane_width = 0.0;
      double median_width = 0.0;
      int sidewalk_count = 0;
      int carriageway_count = 0;
      int lane_count = static_cast<int>(section.lane_bands.size());
      val strips = val::array();
      for (const auto& strip : section.strips) {
        val strip_item = val::object();
        strip_item.set("id", static_cast<double>(strip.id));
        strip_item.set(
            "function",
            strip.function == city::road::StripFunction::kSidewalk
                ? "sidewalk"
                : strip.function == city::road::StripFunction::kShoulder
                      ? "shoulder"
                      : strip.function == city::road::StripFunction::kMedian
                            ? "median"
                            : "carriageway");
        strip_item.set("widthM", strip.width_m);
        strips.call<void>("push", strip_item);
        if (strip.function == city::road::StripFunction::kSidewalk) {
          sidewalk_width += strip.width_m;
          ++sidewalk_count;
        }
        if (strip.function == city::road::StripFunction::kCarriageway) {
          lane_width += strip.width_m;
          ++carriageway_count;
          if (section.lane_bands.empty()) ++lane_count;
        }
        if (strip.function == city::road::StripFunction::kMedian)
          median_width += strip.width_m;
      }
      item.set("strips", strips);
      item.set("sidewalkWidthM", sidewalk_count == 0 ? 0.0 : sidewalk_width / sidewalk_count);
      item.set("laneWidthM", carriageway_count == 0 ? 0.0 : lane_width / carriageway_count);
      item.set("medianWidthM", median_width);
      item.set("laneCount", lane_count);
      val lanes = val::array();
      for (const auto& lane : section.lane_bands) {
        val lane_item = val::object();
        lane_item.set("id", static_cast<double>(lane.id));
        lane_item.set("stripId", static_cast<double>(lane.surface_strip_id));
        lane_item.set("direction", lane.direction == city::road::LaneTravelDirection::kAgainstSegment ? 1 : 0);
        lanes.call<void>("push", lane_item);
      }
      val boundaries = val::array();
      for (const auto& boundary : section.boundaries) {
        val boundary_item = val::object();
        boundary_item.set("id", static_cast<double>(boundary.boundary_id));
        boundary_item.set("role", static_cast<int>(boundary.role));
        boundaries.call<void>("push", boundary_item);
      }
      item.set("lanes", lanes);
      item.set("boundaries", boundaries);
      item.set("hasCenterLine",
               road_has_auto_marking(section, city::road::MarkingRole::kCenterLine) ||
                   road_has_auto_marking(section, city::road::MarkingRole::kLaneSeparator));
      item.set("hasOuterLines",
               road_has_auto_marking(section, city::road::MarkingRole::kCarriagewayEdge));
      layout_templates.call<void>("push", item);
    }
    val editable_segments = val::array();
    const auto editable_value = [&graph](const city::road::RoadSegment& segment,
                                   const city::road::BezierSpan& span) {
      const bool linear =
          segment.shape.intent == city::road::SegmentShapeIntent::kStraight;
      val item = val::object();
      item.set("id", static_cast<double>(segment.id));
      item.set("nodeAId", static_cast<double>(segment.node_a));
      item.set("nodeBId", static_cast<double>(segment.node_b));
      item.set("kind", linear ? "line" : "bezier");
      val points = val::array();
      const auto push_point = [&points](city::road::Vec2d point) {
        val value = val::object();
        value.set("x", point.x);
        value.set("y", point.y);
        points.call<void>("push", value);
      };
      push_point(span.p0);
      push_point(span.p1);
      push_point(span.p2);
      push_point(span.p3);
      item.set("points", points);
      item.set("carrier", road_structure_key(graph.structures.find(segment.structure)));
      return item;
    };
    editable_values_.append(editable_segments, derived.segments, [&](const auto& item) {
      return item.alignment.spans.size() != 1
                 ? val::array()
                 : editable_value(*graph.segments.find(item.id), item.alignment.spans.front());
    });
    editable_segments = editable_segments.call<val>("flat", 2);
    editable_values_.keep_only_used();
    val conditions = val::array();
    for (const auto& segment : graph.segments) {
      const auto& [laid_years, dirt] = segment.condition;
      if (!laid_years && !dirt) continue;
      val item = val::object();
      item.set("segmentId", static_cast<double>(segment.id));
      item.set("laidYears", laid_years ? val(*laid_years) : val::null());
      item.set("dirt", dirt ? val(*dirt) : val::null());
      conditions.call<void>("push", item);
    }
    val surface_meshes = val::array();
    const auto shaped = [this](const city::road::Mesh& mesh) {
      return road_mesh_value(with_run_shape(mesh).value_or(mesh));
    };
    values_.append(surface_meshes, derived.segment_meshes, shaped);
    values_.append(surface_meshes, derived.connection_meshes, shaped);
    values_.append(surface_meshes, derived.junction_meshes, shaped);
    values_.append(surface_meshes, derived.area_meshes, shaped);
    values_.append(surface_meshes, derived.structure_meshes, shaped);
    surface_meshes = surface_meshes.call<val>("flat");
    val marking_meshes = val::array();
    values_.append(marking_meshes, derived.marking_meshes, road_mesh_value);
    marking_meshes = marking_meshes.call<val>("flat");
    val wear_meshes = val::array();
    values_.append(wear_meshes, derived.wear_meshes, road_wear_value);
    wear_meshes = wear_meshes.call<val>("flat");
    val piers = val::array();
    values_.append(piers, derived.piers, road_pier_value);
    piers = piers.call<val>("flat");
    values_.keep_only_used();
    val areas = val::array();
    for (const auto& area : derived.areas)
      areas.call<void>("push", road_area_value(*graph.areas.find(area.id), area.plane));
    val low_places = val::array();
    for (const auto& headroom : derived.headrooms) {
      val item = val::object();
      item.set("position", road_point_value(headroom.at));
      item.set("clearM", headroom.clear_m);
      item.set("wantedM", headroom.wanted_m);
      low_places.call<void>("push", item);
    }
    val approaches = val::array();
    const auto approach_values = [&graph](const city::road::ResolvedConnection& connection) {
      val values = val::array();
      for (const auto& resolved : connection.approaches) {
        const auto* override = graph.approach_geometry_overrides.find(resolved.key);
        const auto manual = [override](const auto& field) {
          return override != nullptr && field(*override).has_value;
        };
        const auto setback = [](const auto& item) { return item.setback_m; };
        const auto shift = [](const auto& item) { return item.lateral_shift_m; };
        val item = val::object();
        item.set("nodeId", static_cast<double>(resolved.key.node_id));
        item.set("segmentId", static_cast<double>(resolved.key.segment_id));
        item.set("endpointRole", resolved.key.endpoint_role == city::road::EndpointRole::kEnd ? 1 : 0);
        item.set("kind", static_cast<int>(connection.kind));
        item.set("autoSetbackM", resolved.auto_setback_m);
        item.set("resolvedSetbackM", resolved.resolved_setback_m);
        item.set("manualSetback", manual(setback));
        item.set("manualSetbackM", manual(setback) ? override->setback_m.value : 0.0);
        item.set("autoLateralShiftM", resolved.auto_lateral_shift_m);
        item.set("resolvedLateralShiftM", resolved.resolved_lateral_shift_m);
        item.set("manualLateralShift", manual(shift));
        item.set("manualLateralShiftM", manual(shift) ? override->lateral_shift_m.value : 0.0);
        values.call<void>("push", item);
      }
      return values;
    };
    approach_values_.append(approaches, derived.connections, approach_values);
    approaches = approaches.call<val>("flat", 2);
    approach_values_.keep_only_used();
    // Junction marking candidates come from core so the viewer never infers a
    // target approach or boundary.
    val junctions = val::array();
    for (const auto& area : derived.connections) {
      if (area.kind != city::road::NodeConnectionKind::kJunction) continue;
      val junction = val::object();
      junction.set("nodeId", static_cast<double>(area.node_id));
      val gates = val::array();
      for (const auto& approach : area.approaches) {
        const city::road::ConnectionGate& gate = approach.gate;
        val gate_value = val::object();
        gate_value.set("nodeId", static_cast<double>(gate.approach.node_id));
        gate_value.set("segmentId", static_cast<double>(gate.approach.segment_id));
        gate_value.set("endpointRole",
                       gate.approach.endpoint_role == city::road::EndpointRole::kEnd ? 1 : 0);
        val boundaries = val::array();
        for (const auto& boundary : gate.boundaries) {
          if (!boundary.marking.enabled) continue;
          val item = val::object();
          item.set("boundaryId", static_cast<double>(boundary.boundary_id));
          item.set("role", static_cast<int>(boundary.marking.role));
          boundaries.call<void>("push", item);
        }
        gate_value.set("markingBoundaries", boundaries);
        gates.call<void>("push", gate_value);
      }
      junction.set("gates", gates);
      val overrides = val::array();
      for (const auto* row : graph.junction_marking_overrides.referring(area.node_id)) {
        const auto& override = *row;
        val item = val::object();
        item.set("overrideId", static_cast<double>(override.id));
        item.set("action", static_cast<int>(override.action));
        item.set("sourceSegmentId", static_cast<double>(override.source.approach.segment_id));
        item.set("sourceBoundaryId", static_cast<double>(override.source.boundary_id));
        item.set("sourceRole", static_cast<int>(override.source.role));
        item.set("hasTarget", override.target.has_value());
        if (override.target.has_value()) {
          item.set("targetSegmentId", static_cast<double>(override.target->approach.segment_id));
          item.set("targetBoundaryId", static_cast<double>(override.target->boundary_id));
          item.set("targetRole", static_cast<int>(override.target->role));
        }
        overrides.call<void>("push", item);
      }
      junction.set("markingOverrides", overrides);
      junctions.call<void>("push", junction);
    }

    val result = val::object();
    val corridors = val::array();
    for (const auto& corridor : graph.corridors) {
      val item = val::object();
      item.set("id", static_cast<double>(corridor.id));
      item.set("roadLayoutTemplateId",
               static_cast<double>(corridor.layout_template_id));
      double length_m = 0.0;
      val segment_refs = val::array();
      for (const auto& ref : corridor.segments) {
        val ref_item = val::object();
        ref_item.set("segmentId", static_cast<double>(ref.segment_id));
        ref_item.set("reversed", ref.reversed);
        const auto* segment = city::road::FindDerivedSegment(derived, ref.segment_id);
        ref_item.set("lengthM", segment == nullptr ? 0.0 : segment->length_m);
        segment_refs.call<void>("push", ref_item);
        if (segment != nullptr) length_m += segment->length_m;
      }
      item.set("lengthM", length_m);
      item.set("segments", segment_refs);
      corridors.call<void>("push", item);
    }
    result.set("junctions", junctions);
    result.set("segmentCount", graph.segments.size());
    result.set("roadLayoutTemplateCount", graph.layout_templates.size());
    result.set("transitionCount", graph.transitions.size());
    result.set("markingCount", graph.manual_lines.size() + graph.manual_areas.size());
    std::size_t gate_count = 0;
    std::size_t junction_count = 0;
    for (const auto& connection : derived.connections) {
      gate_count += connection.approaches.size();
      if (connection.kind == city::road::NodeConnectionKind::kJunction) ++junction_count;
    }
    result.set("connectionGateCount", gate_count);
    result.set("junctionCount", junction_count);
    result.set("corridorCount", graph.corridors.size());
    result.set("nodes", nodes);
    result.set("centerlineSegments", centerline_segments);
    result.set("lanePaths", lane_paths);
    result.set("corridors", corridors);
    result.set("roadLayoutTemplates", layout_templates);
    result.set("editableSegments", editable_segments);
    result.set("conditions", conditions);
    result.set("surfaceMeshes", surface_meshes);
    result.set("markingMeshes", marking_meshes);
    result.set("wearMeshes", wear_meshes);
    result.set("piers", piers);
    result.set("lowPlaces", low_places);
    result.set("areas", areas);
    result.set("approaches", approaches);
    return result;
  }

private:
public:

  val delete_segment(std::uint64_t segment_id) {
    const auto result = edit([&] { return state_->DeleteSegment({segment_id}); });
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  val split_segment_at_distance(const val& input) {
    const auto result = edit([&] {
      return state_->SplitSegmentAtDistance({input["segmentId"].as<city::road::RoadSegmentId>(),
                                             input["segmentDistanceM"].as<double>()});
    });
    val output =
        road_result_value(result.ok, result.error, result.failure_category);
    if (result.ok) {
      output.set("segmentId", static_cast<double>(result.value));
    }
    return output;
  }

  val move_node(const val& input) {
    const auto result = edit([&] {
      return state_->MoveNode({input["nodeId"].as<city::road::RoadNodeId>(),
                               {input["x"].as<double>(), input["y"].as<double>()}});
    });
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  val preview_move_node(const val& input) const {
    city::road::RoadState trial = *state_;
    const auto moved = trial.MoveNode(city::road::MoveNodeRequest{
        input["nodeId"].as<city::road::RoadNodeId>(),
        city::road::Vec2d{input["x"].as<double>(), input["y"].as<double>()}});
    val result = road_result_value(moved.ok, moved.error, moved.failure_category);
    result.set("meshes", moved.ok ? changed_meshes(trial.derived()) : val::array());
    return result;
  }

  // An area without an ID is new.
  val set_area(const val& input) {
    const city::road::RoadArea area = road_area(input);
    return change_area([&] {
      if (area.id != 0) {
        const auto edited = state_->EditRoadArea({area});
        return edited.ok ? city::road::Result<city::road::RoadAreaId>::Ok(area.id)
                         : city::road::Result<city::road::RoadAreaId>::Fail(edited.failure_category, edited.error);
      }
      return state_->AddRoadArea({area});
    });
  }

  val remove_area(std::uint64_t area_id) {
    return change_area([&] {
      const auto removed = state_->RemoveRoadArea({area_id});
      return removed.ok ? city::road::Result<city::road::RoadAreaId>::Ok(area_id)
                        : city::road::Result<city::road::RoadAreaId>::Fail(removed.failure_category, removed.error);
    });
  }

  val preview_area(const val& input) const {
    city::road::RoadState trial = *state_;
    const auto edited = trial.EditRoadArea({road_area(input)});
    val result = road_result_value(edited.ok, edited.error, edited.failure_category);
    result.set("meshes", edited.ok ? changed_meshes(trial.derived()) : val::array());
    return result;
  }

  val edit_segment(std::uint64_t segment_id, const val& input) {
    const auto shape = city::road::SegmentShapeFromPath(road_path_value(input));
    if (!shape.ok) return road_result_value(false, shape.error, shape.failure_category);
    const auto result = edit([&] { return state_->EditSegmentShape({segment_id, shape.value}); });
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  val preview_edit_segment(std::uint64_t segment_id, const val& input) const {
    city::road::RoadState trial = *state_;
    const auto shape = city::road::SegmentShapeFromPath(road_path_value(input));
    if (!shape.ok) return road_result_value(false, shape.error, shape.failure_category);
    const auto edited = trial.EditSegmentShape(city::road::EditSegmentShapeRequest{segment_id, shape.value});
    val result = road_result_value(edited.ok, edited.error, edited.failure_category);
    val meshes = val::array();
    if (edited.ok) {
      for (const auto& mesh : trial.derived().segment_meshes) {
        if (mesh.owner_segment_id == segment_id) meshes.call<void>("push", road_mesh_value(mesh));
      }
    }
    result.set("meshes", meshes);
    return result;
  }

  val update_section_template(const val& input) {
    const auto id = input["id"].as<city::road::RoadLayoutTemplateId>();
    const auto* it = state_->graph().layout_templates.find(id);
    if (it == nullptr) {
      return road_result_value(false, "section template does not exist", city::road::CommitFailureCategory::kInvalidInput);
    }
    city::road::RoadLayoutTemplate section = *it;
    // Only the caller knows which width the edit meant to hold still.
    const val alignment_offset = input["alignmentOffsetFromLeftM"];
    if (alignment_offset.isUndefined() || alignment_offset.isNull()) {
      return road_result_value(false, "road layout alignment offset is required",
                               city::road::CommitFailureCategory::kInvalidInput);
    }
    section.alignment_offset_from_left_m = alignment_offset.as<double>();
    const double sidewalk_width = input["sidewalkWidthM"].as<double>();
    const double lane_width = input["laneWidthM"].as<double>();
    const double median_width = input["medianWidthM"].as<double>();
    for (auto& strip : section.strips) {
      const double previous_width = strip.width_m;
      if (strip.function == city::road::StripFunction::kSidewalk)
        strip.width_m = sidewalk_width;
      if (strip.function == city::road::StripFunction::kCarriageway)
        strip.width_m = lane_width;
      if (strip.function == city::road::StripFunction::kMedian)
        strip.width_m = median_width;
      if (previous_width > 0.0 && strip.width_m != previous_width) {
        for (auto& lane : section.lane_bands) {
          if (lane.surface_strip_id != strip.id) continue;
          const double scale = strip.width_m / previous_width;
          lane.lateral_start_m *= scale;
          lane.lateral_end_m *= scale;
        }
      }
    }
    const val class_key = input["roadClass"];
    if (class_key.isString()) {
      const auto road_class = road_class_value(class_key.as<std::string>());
      if (!road_class.has_value()) {
        return road_result_value(false, "road layout class is unknown",
                                 city::road::CommitFailureCategory::kInvalidInput);
      }
      section.road_class = *road_class;
    }
    const val lines = input["lines"];
    const auto line_count = lines.isUndefined() ? 0u : lines["length"].as<unsigned>();
    for (unsigned index = 0; index < line_count; ++index) {
      const val line = lines[index];
      const auto boundary = std::find_if(
          section.boundaries.begin(), section.boundaries.end(),
          [id = line["boundaryId"].as<city::road::BoundaryId>()](const auto& item) {
            return item.boundary_id == id;
          });
      const val marking = line["marking"];
      const auto policy = marking.isNull() || marking.isUndefined()
                              ? std::optional{city::road::AutoMarkingPolicy{}}
                              : road_marking_policy(marking);
      if (boundary == section.boundaries.end() || !policy.has_value()) {
        return road_result_value(false, "unknown road line",
                                 city::road::CommitFailureCategory::kInvalidInput);
      }
      boundary->marking = *policy;
    }
    const auto result = edit([&] { return state_->EditRoadLayoutTemplate({std::move(section)}); });
    return road_result_value(result.ok, result.error, result.failure_category);
  }

  static std::vector<city::road::StreetChoice> street_choices(const val& input) {
    std::vector<city::road::StreetChoice> choices{};
    for (unsigned at = 0; at < input["length"].as<unsigned>(); ++at)
      choices.push_back({input[at]["roadLayoutTemplateId"].as<city::road::RoadLayoutTemplateId>(),
                         input[at]["cornerRadiusM"].as<double>(), input[at]["weight"].as<double>()});
    return choices;
  }

  static std::vector<city::road::StreetRank> street_ranks(const val& input) {
    using city::road::StreetForm;
    static const std::map<std::string, StreetForm> kForms{
        {"straight", StreetForm::kStraight}, {"curved", StreetForm::kCurved}, {"crooked", StreetForm::kCrooked}, {"stepped", StreetForm::kStepped},
        {"turned", StreetForm::kTurned},     {"looped", StreetForm::kLooped},   {"blind", StreetForm::kBlind}};
    std::vector<city::road::StreetRank> ranks{};
    for (unsigned at = 0; at < input["length"].as<unsigned>(); ++at) {
      city::road::StreetRank rank{input[at]["longM"].as<double>(), input[at]["shortM"].as<double>(),
                                  street_choices(input[at]["choices"]), input[at]["mostLeanRad"].as<double>(),
                                  input[at]["mostOffCentre"].as<double>()};
      const val forms = input[at]["forms"];
      for (unsigned index = 0; index < forms["length"].as<unsigned>(); ++index)
        rank.forms.push_back({kForms.at(forms[index]["form"].as<std::string>()), forms[index]["weight"].as<double>(),
                              street_choices(forms[index]["choices"])});
      ranks.push_back(std::move(rank));
    }
    return ranks;
  }

  val lay_streets(const val& input) {
    city::road::StreetPlanRequest request{};
    const val outline = input["outline"];
    for (unsigned at = 0; at < outline["length"].as<unsigned>(); ++at)
      request.outline.push_back({outline[at][0].as<double>(), outline[at][1].as<double>()});
    request.beyond_m = input["beyondM"].as<double>();
    request.seed = static_cast<std::uint64_t>(input["seed"].as<double>());
    request.ranks = street_ranks(input["ranks"]);
    const val quarters = input["quarters"];
    for (unsigned at = 0; at < quarters["length"].as<unsigned>(); ++at)
      request.quarters.push_back({quarters[at]["weight"].as<double>(), street_ranks(quarters[at]["ranks"])});
    const auto plan = city::road::PlanStreets(request);
    if (!plan.ok) return road_result_value(false, plan.error, plan.failure_category);
    Moment before{*state_, roadside_};
    const auto laid = city::road::LayStreets(*state_, plan.value.streets, [this] { follow_roads(); });
    if (laid.laid > 0) remember(std::move(before));
    val output = road_result_value(laid.laid > 0, laid.refused.empty() ? std::string{} : laid.refused.front().why,
                                   city::road::CommitFailureCategory::kInvalidInput);
    output.set("laid", static_cast<double>(laid.laid));
    val refused = val::array();
    for (const auto& [street, why] : laid.refused) {
      val item = val::object();
      item.set("startX", street.start.x);
      item.set("startY", street.start.y);
      item.set("endX", street.end.x);
      item.set("endY", street.end.y);
      item.set("why", why);
      refused.call<void>("push", item);
    }
    output.set("refused", refused);
    val parts = val::array();
    for (const auto& quarter : plan.value.quarters) {
      val outline = val::array();
      for (const auto& corner : quarter.outline) {
        val point = val::array();
        point.call<void>("push", corner.x);
        point.call<void>("push", corner.y);
        outline.call<void>("push", point);
      }
      val item = val::object();
      item.set("kind", static_cast<double>(quarter.kind));
      item.set("outline", outline);
      parts.call<void>("push", item);
    }
    output.set("quarters", parts);
    return output;
  }

  // docs/road/operation_semantics.md has the table. Does nothing with no edit left.
  val undo_segment() {
    if (undo_.empty()) return road_result_value(true, {});
    Moment moment = std::move(undo_.back());
    undo_.pop_back();
    const std::vector<city::roadside::Standing> now = roadside_.standings();
    std::vector<city::road::AddSideOverrideRequest> driveways{};
    for (const auto& item : state_->graph().side_overrides) {
      const auto* segment = city::road::FindDerivedSegment(state_->derived(), item.segment_id);
      if (!item.generated || segment == nullptr) continue;
      const double middle_m =
          item.middle.kind == city::road::DistanceRefKind::kFromStart ? item.middle.value : segment->length_m - item.middle.value;
      driveways.push_back({item.segment_id, item.side, middle_m, item.length_m, item.edge_step_m, item.ramp_m});
    }
    *state_ = std::move(moment.roads);
    roadside_ = std::move(moment.roadside);
    posts_.Return(roadside_, moment.after, now);
    read_ground();
    const auto kept = state_->SetGeneratedSideOverrides(driveways);
    return road_result_value(kept.ok, kept.error, kept.failure_category);
  }

  val clear() {
    undo_.clear();
    state_ = std::make_unique<city::road::RoadState>();
    roadside_ = {};
    posts_.Restart();
    ways_in_.clear();
    read_ground();
    return road_result_value(true, {});
  }

  std::string save_state() const {
    const auto result = state_->Save();
    if (!result.ok) throw std::runtime_error(result.error);
    return result.value + roadside_.Save();
  }

  val load_state(const std::string& text) {
    const std::size_t roadside_begin = text.rfind("\nroadside ");
    const auto loaded = city::road::RoadState::Load(
        roadside_begin == std::string::npos ? text : text.substr(0, roadside_begin + 1));
    if (!loaded.ok) {
      return road_result_value(false, loaded.error, loaded.failure_category);
    }
    city::roadside::RoadsideState roadside{};
    if (roadside_begin != std::string::npos) {
      const auto beside = roadside.Load(text.substr(roadside_begin + 1));
      if (!beside.ok)
        return road_result_value(false, beside.error, city::road::CommitFailureCategory::kInvalidInput);
    }
    undo_.clear();
    roadside_ = std::move(roadside);
    posts_.Restart();
    ways_in_.clear();
    *state_ = loaded.value;
    read_ground();
    return road_result_value(true, {});
  }

private:
  // The ID of a structure in a road, which takes it in if it is new there.
  static city::road::Result<city::road::RoadStructureId>
  structure_in(city::road::RoadState& state, const val& input) {
    using Out = city::road::Result<city::road::RoadStructureId>;
    if (input.isUndefined() || input.isNull()) return Out::Ok(0);
    const auto kind = road_structure_kind(input["kind"].as<std::string>());
    const auto style = road_surface_style_id(input["material"].as<std::string>());
    if (!kind.has_value() || !style.has_value())
      return Out::Fail(city::road::CommitFailureCategory::kInvalidInput, "road structure is not known");
    city::road::RoadStructure structure{};
    structure.kind = *kind;
    structure.style_id = *style;
    structure.headroom_below_m = input["headroomBelowM"].as<double>();
    const val contour = input["contour"];
    for (unsigned index = 0; index < contour["length"].as<unsigned>(); ++index)
      structure.contour.push_back({contour[index]["lateralM"].as<double>(), contour[index]["heightM"].as<double>()});
    const val piers = input["piers"];
    structure.piers = {piers["spacingM"].as<double>(), piers["columnWidthM"].as<double>(),
                       piers["clearM"].as<double>(), piers["reachM"].as<double>()};
    for (const auto& known : state.graph().structures) {
      structure.id = known.id;
      if (structure == known) return Out::Ok(known.id);
    }
    structure.id = 0;
    return state.AddRoadStructure({structure});
  }

  static city::road::Result<city::road::RoadSegmentId>
  add_segment_to(city::road::RoadState& state, const val& input) {
    const auto path = road_path_value(input);
    if (path.spans.empty()) {
      return city::road::Result<city::road::RoadSegmentId>::Fail(
          city::road::CommitFailureCategory::kNotImplemented,
          "unsupported road primitive");
    }
    const auto start_node_id = input["startNodeId"].as<std::uint64_t>();
    const auto start_segment_id = input["startSegmentId"].as<std::uint64_t>();
    const auto end_node_id = input["endNodeId"].isUndefined()
                                 ? city::road::RoadNodeId{0}
                                 : input["endNodeId"].as<city::road::RoadNodeId>();
    const auto end_segment_id = input["endSegmentId"].isUndefined()
                                    ? city::road::RoadSegmentId{0}
                                    : input["endSegmentId"].as<city::road::RoadSegmentId>();
    const auto extension_corridor_id =
        input["extensionCorridorId"].isUndefined()
            ? city::road::RoadCorridorId{0}
            : input["extensionCorridorId"].as<city::road::RoadCorridorId>();
    const double start_segment_distance_m = input["startSegmentDistanceM"].as<double>();
    const double end_segment_distance_m = input["endSegmentDistanceM"].isUndefined()
                                              ? 0.0
                                              : input["endSegmentDistanceM"].as<double>();
    const auto layout_template_id = input["roadLayoutTemplateId"].isUndefined()
                                         ? city::road::RoadLayoutTemplateId{0}
                                         : input["roadLayoutTemplateId"].as<city::road::RoadLayoutTemplateId>();
    const double corner_radius_m = input["junctionCornerRadiusM"].isUndefined()
                                       ? city::road::kDefaultRoadCornerRadiusM
                                       : input["junctionCornerRadiusM"].as<double>();
    const std::optional<double> start_elevation_m =
        input["startElevationM"].isUndefined()
            ? std::nullopt
            : std::optional<double>{input["startElevationM"].as<double>()};
    const std::optional<double> end_elevation_m =
        input["endElevationM"].isUndefined()
            ? std::nullopt
            : std::optional<double>{input["endElevationM"].as<double>()};
    const auto carried = structure_in(state, input["structure"]);
    if (!carried.ok) return carried;
    const city::road::RoadStructureId structure = carried.value;
    const auto follows_ground = [&input](const char* end) {
      const val value = input[end];
      return !value.isUndefined() && value.as<bool>();
    };
    const bool start_follows = follows_ground("startFollowsGround");
    const bool end_follows = follows_ground("endFollowsGround");
    if ((start_node_id != 0 || start_segment_id != 0 ||
         extension_corridor_id != 0) &&
        (end_node_id != 0 || end_segment_id != 0)) {
      return state.AddSegmentBetween(city::road::AddSegmentBetweenRequest{
          path, layout_template_id,
          city::road::RoadConnectionTarget{start_node_id, start_segment_id,
                                           start_segment_distance_m},
          city::road::RoadConnectionTarget{end_node_id, end_segment_id,
                                           end_segment_distance_m},
          corner_radius_m, structure});
    }
    if (end_segment_id != 0) {
      return state.AddSegmentConnectedToSegment(
          city::road::AddSegmentConnectedToSegmentRequest{
              path, layout_template_id, end_segment_id,
              end_segment_distance_m, city::road::EndpointRole::kEnd,
              corner_radius_m, start_elevation_m, start_follows, structure});
    }
    if (end_node_id != 0) {
      return state.AddSegmentConnectedTo(
          city::road::AddSegmentConnectedToRequest{
              path, layout_template_id, end_node_id,
              city::road::EndpointRole::kEnd, corner_radius_m,
              start_elevation_m, start_follows, structure});
    }
    if (extension_corridor_id != 0) {
      return state.ExtendCorridorFromEnd(
          city::road::ExtendCorridorFromEndRequest{
              extension_corridor_id, start_node_id, path,
              layout_template_id, road_shape_intent(input),
              end_elevation_m, end_follows, structure});
    }
    if (start_segment_id != 0) {
      return state.AddSegmentConnectedToSegment(
          city::road::AddSegmentConnectedToSegmentRequest{path, layout_template_id, start_segment_id, start_segment_distance_m,
                                                          city::road::EndpointRole::kStart, corner_radius_m, end_elevation_m, end_follows,
                                                          structure});
    }
    if (start_node_id != 0) {
      return state.AddSegmentConnectedTo(
          city::road::AddSegmentConnectedToRequest{path, layout_template_id, start_node_id,
                                                   city::road::EndpointRole::kStart, corner_radius_m, end_elevation_m, end_follows,
                                                   structure});
    }
    return state.AddSegment(city::road::AddSegmentRequest{
          path, layout_template_id, road_shape_intent(input), corner_radius_m,
          start_elevation_m, end_elevation_m, start_follows, end_follows, structure});
  }

  struct StyledRunShape {
    city::road::RenderStyleRef style{};
    city::road::RunShape shape{};
  };

  // Each run takes the first shape made for its profile. A mesh is replaced as
  // a whole, so faces from two sources never meet inside one.
  std::optional<city::road::Mesh> with_run_shape(const city::road::Mesh& mesh) const {
    if (mesh.runs.empty()) return std::nullopt;
    city::road::Mesh shaped = mesh;
    shaped.vertices.clear();
    shaped.normals.clear();
    shaped.uv0.clear();
    shaped.laid.clear();
    shaped.indices.clear();
    for (const auto& run : mesh.runs) {
      if (std::ranges::none_of(run_shapes_, [&](const StyledRunShape& item) {
            return item.style == mesh.style && city::road::LayAlong(run, item.shape, shaped);
          }))
        return std::nullopt;
    }
    shaped.material_groups = {{mesh.style, 0, static_cast<std::uint32_t>(shaped.indices.size())}};
    return shaped;
  }

  void read_ground() {
    if (ground_ == nullptr) return;
    state_->UseGround([ground = ground_](city::road::Vec2d at) {
      return ground->HeightAt(at.x, at.y);
    });
  }

  struct EdgeOrder {
    bool operator()(const city::roadside::EdgeKey& a, const city::roadside::EdgeKey& b) const {
      return std::pair{a.road, a.side} < std::pair{b.road, b.side};
    }
  };
  struct DrawnFence {
    std::uint64_t id = 0;
    city::roadside::FenceKind kind{};
    std::vector<city::roadside::Point> points{};
    std::vector<double> plot_z{};
    val value = val::undefined();
  };

  static city::roadside::EdgeKey edge_key(std::uint64_t segment_id, city::road::RoadSide side) {
    return {segment_id, side == city::road::RoadSide::kLeft ? city::roadside::Side::kLeft
                                                            : city::roadside::Side::kRight};
  }

  static city::roadside::End end_of(const city::road::ApproachKey& approach) {
    return approach.endpoint_role == city::road::EndpointRole::kStart ? city::roadside::End::kStart
                                                                     : city::roadside::End::kEnd;
  }

  // Walls beside the road change from metre to metre, also along a straight.
  static std::vector<city::roadside::Point> every_metre(const std::vector<city::road::Vec3d>& points,
                                                        const std::vector<double>* along_m,
                                                        std::vector<double>& out_along_m) {
    std::vector<city::roadside::Point> line{};
    for (std::size_t index = 0; index < points.size(); ++index) {
      const auto& b = points[index];
      const int parts = index == 0 ? 1
                                   : std::max(1, static_cast<int>(std::ceil(std::hypot(
                                                     b.x - points[index - 1].x, b.y - points[index - 1].y))));
      for (int part = index == 0 ? 1 : 0; part < parts; ++part) {
        const auto& a = points[index == 0 ? 0 : index - 1];
        const double t = static_cast<double>(part + 1) / parts;
        const auto mix = [t](double from, double to) { return from + (to - from) * t; };
        line.push_back({mix(a.x, b.x), mix(a.y, b.y), mix(a.z, b.z)});
        if (along_m != nullptr)
          out_along_m.push_back(mix((*along_m)[index == 0 ? 0 : index - 1], (*along_m)[index]));
      }
      if (index == 0) {
        line.push_back({b.x, b.y, b.z});
        if (along_m != nullptr) out_along_m.push_back(along_m->front());
      }
    }
    return line;
  }

  static city::roadside::EdgeLine edge_line(const city::road::RoadEdge& edge) {
    city::roadside::EdgeLine line{edge_key(edge.segment_id, edge.side), {}, {}, edge.segment_length_m};
    line.points = every_metre(edge.points, &edge.segment_distances_m, line.along_m);
    return line;
  }

  // docs/roadside/architecture.md says where the numbers come from.
  static constexpr city::roadside::SignRules kSignRules{{0.03025, 0.2, 0.25, 3.0}, 3.0, 1.2, 0.6, 0.3, 5.0};
  // A pole past the gutter leaves room for a car on a road this wide.
  static constexpr double kRoomForPoleM = 3.5;
  static constexpr city::roadside::PostRules kPoleRules{{0.19, 0.2, 0.25, 3.0}, 0.6, 0.5};
  static constexpr city::roadside::JoinRules kPoleJoin{30.0, 3.0};
  // docs/roadside/architecture.md: a trunk turns no more than 20 degrees off its road.
  static constexpr double kTrunkAhead = 0.94;
  // Past the longest span, and so past all a row or the end of a line looks for.
  static constexpr double kRowLooksM = 80.0;

  struct Walked {
    const city::road::RoadEdge* edge = nullptr;
    bool forward = true;
  };

  static std::unordered_set<std::uint64_t> node_ids(const val& list) {
    std::unordered_set<std::uint64_t> ids{};
    for (std::size_t index = 0; index < list["length"].as<std::size_t>(); ++index)
      ids.insert(std::stoull(list[index].as<std::string>()));
    return ids;
  }

  static std::vector<city::roadside::Post> holders_in(const city::web::Box& box, const city::web::WiresByPlace& wires) {
    std::vector<city::roadside::Post> holders{};
    for (const auto id : wires.SupportsNear(box)) holders.push_back({id, wires.support(id).at});
    return holders;
  }

  static bool carries(const city::wire::CoreView& view, const city::web::WiresByPlace::Line& line, int bundle_template_id) {
    return std::ranges::any_of(line.bundles, [&](const auto id) {
      const auto* bundle = view.bundles().find(id);
      return bundle != nullptr && static_cast<int>(bundle->bundle_template_id) == bundle_template_id;
    });
  }

  // What only a pole can hold: the poles that carry it, and its ends at a mouth
  // with what they look towards.
  struct Grounded {
    std::vector<city::roadside::Post> carriers{};
    std::vector<std::pair<city::roadside::Point, city::roadside::Point>> ends{};
  };

  Grounded grounded_in(const city::web::Box& box, const WireState& wire) const {
    const city::wire::CoreView view(wire.core());
    const city::web::WiresByPlace& wires = wire.by_place();
    const auto only_poles_hold = [&view](const auto id) {
      const auto* bundle = view.bundles().find(id);
      const auto kind = bundle == nullptr ? view.bundle_templates().end() : view.bundle_templates().find(bundle->bundle_template_id);
      return kind != view.bundle_templates().end() && !kind->second.allow_midair_branch;
    };
    Grounded found{};
    for (const auto id : wires.SupportsNear(box)) {
      const auto& support = wires.support(id);
      const auto held = wires.LinesAt(id);
      if (support.pole == 0 ||
          !std::ranges::any_of(held, [&](const auto* line) { return std::ranges::any_of(line->bundles, only_poles_hold); }))
        continue;
      found.carriers.push_back({id, support.at});
      if (held.size() != 1 || !at_a_mouth(support.pole)) continue;
      const auto& back = wires.support(held.front()->a == id ? held.front()->b : held.front()->a).at;
      found.ends.emplace_back(support.at, city::roadside::Point{2.0 * support.at.x - back.x, 2.0 * support.at.y - back.y, support.at.z});
    }
    return found;
  }

  static std::optional<city::roadside::Post> fed_from(const city::roadside::Point& end,
                                                      const std::optional<city::roadside::Point>& toward,
                                                      const std::vector<city::roadside::Post>& carriers,
                                                      const std::vector<std::vector<city::roadside::Point>>& land_edges) {
    if (!toward.has_value()) return std::nullopt;
    city::roadside::JoinRules rules = kPoleJoin;
    rules.ahead = kTrunkAhead;
    const auto join = city::roadside::join_ahead(end, *toward, {}, carriers, land_edges, rules);
    if (!join.has_value()) return std::nullopt;
    return *std::ranges::find(carriers, *join->object, &city::roadside::Post::object);
  }

  static std::vector<city::roadside::Line> lines_in(const city::web::Box& box, const city::web::WiresByPlace& wires) {
    return lines_in(box, wires, [](const auto&) { return true; });
  }

  static std::vector<city::roadside::Line> lines_in(const city::web::Box& box, const city::web::WiresByPlace& wires,
                                                    const auto& wanted) {
    std::vector<city::roadside::Line> lines{};
    for (const auto* line : wires.LinesNear(box))
      if (wanted(*line)) lines.push_back({{line->a, wires.support(line->a).at}, {line->b, wires.support(line->b).at}});
    return lines;
  }

  static val join_value(const city::roadside::Join& join, const std::vector<city::roadside::Line>& lines) {
    val pick = val::object();
    pick.set("hitKind", static_cast<int>(join.object ? PickHitKind::kNode : PickHitKind::kSegment));
    pick.set("hitId", std::to_string(join.object.value_or(0)));
    pick.set("hitX", join.at.x);
    pick.set("hitY", join.at.y);
    pick.set("hitZ", join.at.z);
    const bool part_way = !join.object.has_value();
    const city::roadside::Line line = part_way ? lines[join.line] : city::roadside::Line{};
    pick.set("hasSegmentEndpoints", part_way);
    pick.set("segmentNodeAId", std::to_string(line.a.object));
    pick.set("segmentNodeBId", std::to_string(line.b.object));
    pick.set("segmentEndpointAX", line.a.at.x);
    pick.set("segmentEndpointAY", line.a.at.y);
    pick.set("segmentEndpointAZ", line.a.at.z);
    pick.set("segmentEndpointBX", line.b.at.x);
    pick.set("segmentEndpointBY", line.b.at.y);
    pick.set("segmentEndpointBZ", line.b.at.z);
    return pick;
  }

  // Whether poles or wires already run along this side of the road.
  bool has_line(const city::road::RoadEdge& edge, const city::web::WiresByPlace& wires) const {
    const auto key = edge_key(edge.segment_id, edge.side);
    if (std::ranges::any_of(roadside_.standings(), [&](const auto& standing) { return standing.edge == key; })) return true;
    constexpr double kBesideM = 2.5;
    const auto& middle = edge.points[edge.points.size() / 2];
    return std::ranges::any_of(lines_in(city::web::box_of(std::array{middle}).grown(kBesideM), wires), [&](const auto& line) {
      const double dx = line.b.at.x - line.a.at.x;
      const double dy = line.b.at.y - line.a.at.y;
      const double square = std::max(dx * dx + dy * dy, 1e-9);
      const double t = std::clamp(((middle.x - line.a.at.x) * dx + (middle.y - line.a.at.y) * dy) / square, 0.0, 1.0);
      if (std::hypot(line.a.at.x + dx * t - middle.x, line.a.at.y + dy * t - middle.y) > kBesideM) return false;
      const double along = (edge.points.back().x - edge.points.front().x) * dx +
                           (edge.points.back().y - edge.points.front().y) * dy;
      const double chord_m = std::hypot(edge.points.back().x - edge.points.front().x,
                                        edge.points.back().y - edge.points.front().y);
      return std::abs(along) > 0.8 * chord_m * std::sqrt(square);
    });
  }

  static bool leaves_by(const Walked& step, const city::road::ResolvedApproach& approach) {
    return approach.key.segment_id == step.edge->segment_id &&
           approach.key.endpoint_role == (step.forward ? city::road::EndpointRole::kEnd : city::road::EndpointRole::kStart);
  }

  // Where the step walks off its road.
  const city::road::ResolvedConnection* connection_after(const Walked& step) const {
    const auto* segment = state_->graph().segments.find(step.edge->segment_id);
    const auto* found = city::road::FindResolvedConnection(state_->derived(), step.forward ? segment->node_b : segment->node_a);
    if (found == nullptr || std::ranges::none_of(found->approaches, [&](const auto& approach) { return leaves_by(step, approach); }))
      return nullptr;
    return found;
  }

  // Goes on from the last road of the row for as long as it is one road.
  // `meets` says whether others are there where it stops.
  void walk_on(std::vector<Walked>& row, const city::web::WiresByPlace& wires, bool& meets) const {
    constexpr double kStraight = 0.94; // the cosine of 20 degrees
    while (true) {
      const Walked last = row.back();
      const auto here = [&](const auto& approach) { return leaves_by(last, approach); };
      const auto* connection = connection_after(last);
      meets = connection != nullptr && connection->approaches.size() > 1;
      if (!meets) return;
      const auto own = std::ranges::find_if(connection->approaches, here);
      const city::road::ResolvedApproach* next = nullptr;
      double best = kStraight;
      for (const auto& approach : connection->approaches) {
        if (here(approach)) continue;
        const double straight = -(own->tangent.x * approach.tangent.x + own->tangent.y * approach.tangent.y) /
                                std::max(1e-9, std::hypot(own->tangent.x, own->tangent.y) *
                                                   std::hypot(approach.tangent.x, approach.tangent.y));
        const bool only = connection->approaches.size() == 2;
        if (connection->through.has_value() && own->runs_through != approach.runs_through) continue;
        if (!only && !own->runs_through && straight <= best) continue;
        next = &approach;
        best = straight;
      }
      if (next == nullptr) return;
      const bool forward = next->key.endpoint_role == city::road::EndpointRole::kStart;
      const auto side = forward == last.forward ? last.edge->side
                        : last.edge->side == city::road::RoadSide::kLeft ? city::road::RoadSide::kRight
                                                                         : city::road::RoadSide::kLeft;
      const auto edges = edges_of(next->key.segment_id);
      const auto found = std::ranges::find(edges, side, &city::road::RoadEdge::side);
      const auto* segment = state_->graph().segments.find(next->key.segment_id);
      if (found == edges.end() || segment == nullptr || segment->structure != 0 ||
          std::ranges::any_of(edges, [&](const auto* edge) { return has_line(*edge, wires); }) ||
          std::ranges::any_of(row, [&](const Walked& step) { return step.edge->segment_id == next->key.segment_id; }))
        return;
      row.push_back({*found, forward});
    }
  }

  // Whether the pole is the last one before a junction or a bend.
  bool at_a_mouth(std::uint64_t pole) const {
    constexpr double kNearM = 25.0;
    const auto standing = std::ranges::find(roadside_.standings(), pole, &city::roadside::Standing::object);
    if (standing == roadside_.standings().end() || standing->at.value_m > kNearM) return false;
    const auto* road = state_->graph().segments.find(standing->edge.road);
    if (road == nullptr) return false;
    const auto* connection = city::road::FindResolvedConnection(
        state_->derived(), standing->at.from == city::roadside::End::kStart ? road->node_a : road->node_b);
    return connection != nullptr && connection->approaches.size() > 1 &&
           std::ranges::any_of(connection->approaches, [&](const auto& approach) {
             return approach.key.segment_id == standing->edge.road && end_of(approach.key) == standing->at.from;
           });
  }

  // Where a road lets cars or people through its edge.
  std::vector<std::pair<double, double>> ways_in(const city::road::RoadEdge& edge) const {
    std::vector<std::pair<double, double>> ways{};
    if (const auto* segment = city::road::FindDerivedSegment(state_->derived(), edge.segment_id))
      for (const auto& opening : segment->side_overrides)
        if (opening.drawn && opening.side == edge.side) ways.emplace_back(opening.from_m, opening.to_m);
    if (const auto house = ways_in_.find({edge.segment_id, edge.side}); house != ways_in_.end())
      ways.insert(ways.end(), house->second.begin(), house->second.end());
    return ways;
  }

  std::vector<city::roadside::PostEdge> post_edges(double least_road_m, const std::vector<std::uint64_t>* roads = nullptr) const {
    std::vector<city::roadside::PostEdge> edges{};
    for (const auto& edge : state_->derived().edges) {
      if (roads != nullptr && std::ranges::find(*roads, edge.segment_id) == roads->end()) continue;
      city::roadside::EdgeLine line{edge_key(edge.segment_id, edge.side), {}, edge.segment_distances_m,
                                    edge.segment_length_m};
      for (const auto& point : edge.points) line.points.push_back({point.x, point.y, point.z});
      const auto gutter = gutter_of(edge, least_road_m);
      edges.push_back({std::move(line), walkway_m(edge), gutter.width_m, gutter.low_m, ways_in(edge)});
    }
    return edges;
  }

  // The edges round each junction, for who asks what can be seen there.
  std::function<city::web::Surroundings(const city::road::ResolvedConnection&)> surroundings() const {
    struct All {
      std::unordered_map<std::uint64_t, std::vector<const city::road::RoadEdge*>> edges{};
      std::unordered_map<std::uint64_t, std::vector<city::web::CornerEdge>> corners{};
    };
    auto all = std::make_shared<All>();
    for (const auto& edge : state_->derived().edges) all->edges[edge.segment_id].push_back(&edge);
    for (const auto& corner : corners_and_joints()) {
      city::web::CornerEdge line{edge_key(corner.from.segment_id, corner.from_side), edge_key(corner.to.segment_id, corner.to_side)};
      for (const auto& point : corner.points) line.points.push_back({point.x, point.y, point.z});
      all->corners[corner.from.node_id].push_back(std::move(line));
    }
    return [all](const city::road::ResolvedConnection& connection) {
      city::web::Surroundings around{};
      if (const auto found = all->corners.find(connection.node_id); found != all->corners.end())
        for (const auto& corner : found->second) around.corners.push_back(&corner);
      for (const auto& approach : connection.approaches)
        if (const auto found = all->edges.find(approach.key.segment_id); found != all->edges.end())
          around.edges.insert(around.edges.end(), found->second.begin(), found->second.end());
      return around;
    };
  }

  template <typename Connections>
  std::vector<city::roadside::SignPlace> sign_places(const Connections& connections) const {
    std::function<city::web::Surroundings(const city::road::ResolvedConnection&)> around{};
    const city::web::SignRoads roads{
        [this](auto id) { return state_->graph().layout_templates.find(id); },
        [this](auto id) {
          const auto* segment = city::road::FindDerivedSegment(state_->derived(), id);
          return segment == nullptr ? 0.0 : segment->length_m;
        },
        [this](auto id, auto side) {
          city::road::RoadEdge edge{id};
          edge.side = side == city::roadside::Side::kLeft ? city::road::RoadSide::kLeft : city::road::RoadSide::kRight;
          return walkway_m(edge);
        },
        [this](auto id, auto side) {
          city::road::RoadEdge edge{id};
          edge.side = side == city::roadside::Side::kLeft ? city::road::RoadSide::kLeft : city::road::RoadSide::kRight;
          return ways_in(edge);
        },
        [this, &around](const auto& connection) {
          if (!around) around = surroundings();
          return around(connection);
        }};
    std::vector<city::roadside::SignPlace> places{};
    for (const auto& connection : connections) city::web::add_sign_places(connection, roads, places);
    return places;
  }

  const std::vector<city::roadside::RoadSign>& signs_standing() const {
    const FromRoads& roads = from_roads();
    if (!roads.sign_places) roads.sign_places = sign_places(state_->derived().connections);
    if (!roads.edges) roads.edges = post_edges(0.0);
    if (!roads.signs || roads.signs_of != roadside_.standings() || roads.signs_down != roadside_.signs_down()) {
      roads.signs = city::roadside::derive_signs(roadside_, *roads.sign_places, *roads.edges, kSignRules);
      roads.signs_of = roadside_.standings();
      roads.signs_down = roadside_.signs_down();
    }
    return *roads.signs;
  }

  // Of the houses, also where the edge has no step that could be lowered.
  using WaysIn = std::map<std::pair<city::road::RoadSegmentId, city::road::RoadSide>, std::vector<std::pair<double, double>>>;

  // What follows from the roads alone, for as long as they stay as they are.
  struct FromRoads {
    std::uint64_t version = 0;
    city::road::SavedRoadGraph graph{};
    city::road::DerivedRoad derived{};
    WaysIn ways_in{};
    mutable std::optional<std::vector<city::roadside::PostEdge>> edges{};
    mutable std::optional<std::vector<city::roadside::PostEdge>> edges_with_room{};
    mutable std::optional<std::vector<city::roadside::SignPlace>> sign_places{};
    mutable std::optional<std::vector<city::roadside::RoadSign>> signs{};
    mutable std::vector<city::roadside::Standing> signs_of{};
    mutable std::vector<city::roadside::SignKey> signs_down{};
  };

  const FromRoads& from_roads() const {
    const auto& derived = state_->derived();
    if (from_roads_.version == 0 || !(from_roads_.graph == state_->graph()) || from_roads_.derived.edges != derived.edges ||
        from_roads_.derived.connections != derived.connections || from_roads_.derived.corner_edges != derived.corner_edges ||
        from_roads_.derived.segments != derived.segments || from_roads_.ways_in != ways_in_)
      from_roads_ = {from_roads_.version + 1, state_->graph(), derived, ways_in_};
    return from_roads_;
  }

  // Taken down or not.
  std::optional<city::roadside::RoadSign> sign_near(double x, double y) const {
    constexpr double kReachM = 5.0;
    constexpr double kMouthM = 25.0;
    std::vector<city::roadside::SignPlace> places{};
    std::vector<city::road::ResolvedConnection> here{};
    for (const auto& connection : state_->derived().connections) {
      const auto near = std::ranges::any_of(connection.approaches, [&](const auto& approach) {
        return std::hypot(approach.gate.position.x - x, approach.gate.position.y - y) < kMouthM;
      });
      if (near) here.push_back(connection);
    }
    places = sign_places(here);
    std::vector<std::uint64_t> roads{};
    city::roadside::RoadsideState all_shown = roadside_;
    for (const auto& place : places) {
      roads.push_back(place.edge.road);
      if (place.beyond.has_value()) roads.push_back(place.beyond->road);
      static_cast<void>(all_shown.SetSignShown(place.key, true));
    }
    std::optional<city::roadside::RoadSign> nearest{};
    double nearest_m = kReachM;
    for (const auto& sign : city::roadside::derive_signs(all_shown, places, post_edges(0.0, &roads), kSignRules)) {
      const double off_m = std::hypot(sign.at.x - x, sign.at.y - y);
      if (off_m >= nearest_m) continue;
      nearest_m = off_m;
      nearest = sign;
    }
    return nearest;
  }

  // The edge a place belongs to and how far along its road that is.
  std::optional<std::pair<const city::road::RoadEdge*, double>> edge_near(double x, double y,
                                                                            double reach_m = 5.0) const {
    double nearest_m2 = reach_m * reach_m;
    std::optional<std::pair<const city::road::RoadEdge*, double>> found{};
    for (const auto segment_id : roads_near(city::web::box_of(std::array{city::roadside::Point{x, y, 0.0}}).grown(reach_m))) {
      for (const auto* edge : edges_of(segment_id)) {
        for (std::size_t index = 1; index < edge->points.size(); ++index) {
          const auto& a = edge->points[index - 1];
          const auto& b = edge->points[index];
          const double dx = b.x - a.x;
          const double dy = b.y - a.y;
          const double length_m2 = dx * dx + dy * dy;
          if (length_m2 <= 0.0) continue;
          const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length_m2, 0.0, 1.0);
          const double off_x = x - a.x - dx * t;
          const double off_y = y - a.y - dy * t;
          const double square_m2 = off_x * off_x + off_y * off_y;
          if (square_m2 >= nearest_m2) continue;
          nearest_m2 = square_m2;
          const double from = edge->segment_distances_m[index - 1];
          found.emplace(edge, from + (edge->segment_distances_m[index] - from) * t);
        }
      }
    }
    return found;
  }

  struct JunctionPick {
    const city::road::ResolvedConnection* connection = nullptr;
    const city::road::ResolvedJunctionCorner* corner = nullptr;
    // The road the point lies towards.
    std::optional<city::road::ApproachKey> approach{};
  };

  JunctionPick junction_near(double x, double y) const {
    constexpr double kBesideMouthM = 5.0;
    JunctionPick found{};
    double nearest_m = std::numeric_limits<double>::infinity();
    city::road::Vec2d from_node{};
    for (const auto& connection : state_->derived().connections) {
      if (connection.kind != city::road::NodeConnectionKind::kJunction) continue;
      const auto* node = state_->graph().nodes.find(connection.node_id);
      if (node == nullptr) continue;
      const double off_m = std::hypot(x - node->position.x, y - node->position.y);
      double reach_m = 0.0;
      for (const auto& approach : connection.approaches)
        reach_m = std::max(reach_m, std::hypot(approach.gate.position.x - node->position.x,
                                               approach.gate.position.y - node->position.y));
      if (off_m >= nearest_m || off_m > reach_m + kBesideMouthM) continue;
      nearest_m = off_m;
      found.connection = &connection;
      from_node = {x - node->position.x, y - node->position.y};
    }
    if (found.connection == nullptr) return found;
    const auto turn_to = [](double x_from, double y_from, double x_to, double y_to) {
      const double angle = std::atan2(x_from * y_to - y_from * x_to, x_from * x_to + y_from * y_to);
      return angle < 0.0 ? angle + 2.0 * std::numbers::pi : angle;
    };
    const auto out_of = [&](const city::road::ApproachKey& key) {
      for (const auto& approach : found.connection->approaches)
        if (approach.key == key) return approach.gate.tangent;
      return city::road::Vec3d{};
    };
    double most_along_m = -std::numeric_limits<double>::infinity();
    for (const auto& approach : found.connection->approaches) {
      const auto& out = approach.gate.tangent;
      const double along_m = (out.x * from_node.x + out.y * from_node.y) / std::hypot(out.x, out.y);
      if (along_m <= most_along_m) continue;
      most_along_m = along_m;
      found.approach = approach.key;
    }
    for (const auto& corner : found.connection->junction_corners) {
      const auto first = out_of(corner.first_approach);
      const auto second = out_of(corner.second_approach);
      if (turn_to(first.x, first.y, from_node.x, from_node.y) <= turn_to(first.x, first.y, second.x, second.y))
        found.corner = &corner;
    }
    return found;
  }

  const city::road::DerivedSideOverride* opening_at(const city::road::RoadEdge& edge, double distance_m) const {
    const auto* segment = city::road::FindDerivedSegment(state_->derived(), edge.segment_id);
    if (segment == nullptr) return nullptr;
    const auto found = std::ranges::find_if(segment->side_overrides, [&](const auto& item) {
      return item.drawn && item.side == edge.side && item.from_m <= distance_m && distance_m <= item.to_m;
    });
    return found == segment->side_overrides.end() ? nullptr : &*found;
  }

  template <typename Change> val change_area(const Change& change) {
    const auto changed = edit(change);
    val result = road_result_value(changed.ok, changed.error, changed.failure_category);
    if (changed.ok) result.set("areaId", static_cast<double>(changed.value));
    return result;
  }

  bool has_walkway(city::road::RoadSegmentId segment_id, city::road::RoadSide side, double distance_m) const {
    const auto* segment = city::road::FindDerivedSegment(state_->derived(), segment_id);
    return segment != nullptr && state_->WalkwayWidthM(segment_id, side, distance_m, segment->length_m) > 0.0;
  }

  val changed_meshes(const city::road::DerivedRoad& now) const {
    val meshes = val::array();
    for (const auto family :
         {&city::road::DerivedRoad::segment_meshes, &city::road::DerivedRoad::connection_meshes,
          &city::road::DerivedRoad::junction_meshes, &city::road::DerivedRoad::area_meshes,
          &city::road::DerivedRoad::structure_meshes}) {
      (now.*family).parts().for_each_change(
          (state_->derived().*family).parts(), [&meshes](const auto*, const auto* made) {
            if (made == nullptr) return;
            for (const auto& mesh : *made) meshes.call<void>("push", road_mesh_value(mesh));
          });
    }
    return meshes;
  }

  enum class Follows { kRoads, kNothing };

  // Every edit a person makes, which an undo takes back. Nothing follows an
  // edit of the roadside alone, or the last split would be followed twice.
  template <typename Change>
  std::invoke_result_t<const Change&> edit(const Change& change, Follows follows = Follows::kRoads) {
    Moment before{*state_, roadside_};
    auto result = change();
    if (!result.ok) return result;
    if (follows == Follows::kRoads) follow_roads();
    remember(std::move(before));
    return result;
  }

  void follow_roads() {
    city::roadside::RoadChange change{};
    for (const auto& split : state_->last_splits())
      change.splits.push_back({split.segment_id, split.rest_id, split.at_m, split.length_m});
    for (const auto& segment : state_->graph().segments) change.roads.push_back(segment.id);
    roadside_.Follow(change);
    posts_.Follow(change);
  }

  // The walkway between the edge and the carriageway.
  double walkway_m(const city::road::RoadEdge& edge) const {
    const auto& graph = state_->graph();
    const auto* segment = graph.segments.find(edge.segment_id);
    if (segment == nullptr) return 0.0;
    const auto* section = graph.layout_templates.find(segment->layout_template);
    if (section == nullptr) return 0.0;
    double width_m = 0.0;
    const auto& strips = section->strips;
    for (std::size_t index = 0; index < strips.size(); ++index) {
      const auto& strip = edge.side == city::road::RoadSide::kRight ? strips[index] : strips[strips.size() - 1 - index];
      if (strip.function != city::road::StripFunction::kSidewalk) break;
      width_m += strip.width_m;
    }
    return width_m;
  }

  struct Gutter {
    double width_m = 0.0;
    double low_m = 0.0;
  };

  // The gutter at the outer end of a road at least this wide.
  Gutter gutter_of(const city::road::RoadEdge& edge, double least_road_m) const {
    const auto& graph = state_->graph();
    const auto* segment = graph.segments.find(edge.segment_id);
    const auto* section = segment == nullptr ? nullptr : graph.layout_templates.find(segment->layout_template);
    if (section == nullptr || section->boundaries.empty()) return {};
    double width_m = 0.0;
    for (const auto& strip : section->strips) width_m += strip.width_m;
    const auto& end = edge.side == city::road::RoadSide::kRight ? section->boundaries.front() : section->boundaries.back();
    if (width_m < least_road_m || end.role != city::road::BoundaryRole::kCurb || end.contour.empty()) return {};
    const auto by_reach = [](const auto& a, const auto& b) { return std::abs(a.lateral_m) < std::abs(b.lateral_m); };
    const auto [outer, inner] = std::ranges::minmax_element(end.contour, by_reach);
    return {std::abs(inner->lateral_m), outer->height_m - inner->height_m};
  }

  // As it was before an edit, and what stood right after it.
  struct Moment {
    city::road::RoadState roads{};
    city::roadside::RoadsideState roadside{};
    std::vector<city::roadside::Standing> after{};
  };
  static constexpr std::size_t kMostUndone = 30;

  void remember(Moment before) {
    before.after = roadside_.standings();
    undo_.push_back(std::move(before));
    if (undo_.size() > kMostUndone) undo_.pop_front();
  }

  std::deque<Moment> undo_{};
  mutable city::web::RoadsByPlace roads_by_place_{};
  std::unique_ptr<city::road::RoadState> state_;
  city::roadside::RoadsideState roadside_{};
  city::roadside::PostHistory posts_{};
  WaysIn ways_in_{};
  mutable FromRoads from_roads_{};
  std::vector<DrawnFence> drawn_fences_{};
  std::map<city::road::PartOwner, std::pair<std::vector<city::road::Mesh>, val>> broken_{};
  struct Patched {
    std::shared_ptr<const city::road::DerivedSegment> of{};
    std::vector<city::road::SetThrough> things{};
    val mesh;
  };
  std::map<city::road::RoadSegmentId, Patched> patched_{};
  std::shared_ptr<const city::terrain::HeightField> ground_{};
  std::vector<StyledRunShape> run_shapes_{};
  RoadPieceValues values_{};
  RoadPieceValues editable_values_{};
  RoadPieceValues approach_values_{};
};

} // namespace

EMSCRIPTEN_BINDINGS(wire_web_core) {
  emscripten::class_<RoadStateBinding>("RoadState")
      .constructor<>()
      .function("addSegment", &RoadStateBinding::add_segment)
      .function("previewSegment", &RoadStateBinding::preview_segment)
      .function("previewInterval", &RoadStateBinding::preview_interval)
      .function("addRoadLayoutTemplate", &RoadStateBinding::add_section_template)
      .function("setSegmentStructure", &RoadStateBinding::set_segment_structure)
      .function("setSegmentCondition", &RoadStateBinding::set_segment_condition)
      .function("addLane", &RoadStateBinding::add_lane)
      .function("endLane", &RoadStateBinding::end_lane)
      .function("scene", &RoadStateBinding::scene)
      .function("setRunShapes", &RoadStateBinding::set_run_shapes)
      .function("deleteSegment", &RoadStateBinding::delete_segment)
      .function("splitSegmentAtDistance",
                &RoadStateBinding::split_segment_at_distance)
      .function("moveNode", &RoadStateBinding::move_node)
      .function("previewMoveNode", &RoadStateBinding::preview_move_node)
      .function("editSegment", &RoadStateBinding::edit_segment)
      .function("previewEditSegment", &RoadStateBinding::preview_edit_segment)
      .function("updateRoadLayoutTemplate", &RoadStateBinding::update_section_template)
      .function("useGround", &RoadStateBinding::use_ground)
      .function("groundTiles", &RoadStateBinding::ground_tiles)
      .function("fitToGround", &RoadStateBinding::fit_to_ground)
      .function("fences", &RoadStateBinding::fences)
      .function("fenceStretch", &RoadStateBinding::fence_stretch)
      .function("setFence", &RoadStateBinding::set_fence)
      .function("signs", &RoadStateBinding::signs)
      .function("brokenLines", &RoadStateBinding::broken_lines)
      .function("patches", &RoadStateBinding::patches)
      .function("signOutline", &RoadStateBinding::sign_outline)
      .function("toggleSign", &RoadStateBinding::toggle_sign)
      .function("edgeOpening", &RoadStateBinding::edge_opening)
      .function("toggleEdgeOpening", &RoadStateBinding::toggle_edge_opening)
      .function("junctionOutline", &RoadStateBinding::junction_outline)
      .function("setJunctionPriority", &RoadStateBinding::set_junction_priority)
      .function("setCornerCut", &RoadStateBinding::set_corner_cut)
      .function("settlePoles", &RoadStateBinding::settle_poles)
      .function("poleRow", &RoadStateBinding::pole_row)
      .function("blockLines", &RoadStateBinding::block_lines)
      .function("roadsVersion", &RoadStateBinding::roads_version)
      .function("kerbSteps", &RoadStateBinding::kerb_steps)
      .function("setHouseOpenings", &RoadStateBinding::set_house_openings)
      .function("poleRowJoin", &RoadStateBinding::pole_row_join)
      .function("poleRowTrunk", &RoadStateBinding::pole_row_trunk)
      .function("poleRowTails", &RoadStateBinding::pole_row_tails)
      .function("layStreets", &RoadStateBinding::lay_streets)
      .function("setArea", &RoadStateBinding::set_area)
      .function("removeArea", &RoadStateBinding::remove_area)
      .function("previewArea", &RoadStateBinding::preview_area)
      .function("undoSegment", &RoadStateBinding::undo_segment)
      .function("clear", &RoadStateBinding::clear)
      .function("saveState", &RoadStateBinding::save_state)
      .function("loadState", &RoadStateBinding::load_state);

  emscripten::class_<TerrainStateBinding>("TerrainState")
      .constructor<>()
      .function("beginStroke", &TerrainStateBinding::begin_stroke)
      .function("edit", &TerrainStateBinding::edit)
      .function("undo", &TerrainStateBinding::undo)
      .function("clear", &TerrainStateBinding::clear)
      .function("heightAt", &TerrainStateBinding::height_at)
      .function("pick", &TerrainStateBinding::pick)
      .function("saveState", &TerrainStateBinding::save_state)
      .function("loadState", &TerrainStateBinding::load_state);

  emscripten::class_<WireState>("WireState")
      .constructor<>()
      .function("generate", &WireState::generate)
      .function("generatePlacements", &WireState::generate_placements)
      .function("generateBundleVariation", &WireState::generate_bundle_variation)
      .function("extendBundleVariation", &WireState::extend_bundle_variation)
      .function("previewBundleVariation", &WireState::preview_bundle_variation)
      .function("previewExtendBundleVariation", &WireState::preview_extend_bundle_variation)
      .function("previewPlacements", &WireState::preview_placements)
      .function("resolveBranchPick", &WireState::resolve_branch_pick)
      .function("previewResolveBranchPick", &WireState::preview_resolve_branch_pick)
      .function("resolveBundleVariationBranchPick",
                &WireState::resolve_bundle_variation_branch_pick)
      .function("clearPendingSupportNodes", &WireState::clear_pending_support_nodes)
      .function("lastGenerationTiming", &WireState::last_generation_timing)
      .function("visualScene", &WireState::visual_scene)
      .function("visualSceneUpdate", &WireState::visual_scene_update)
      .function("serviceLines", &WireState::service_lines)
      .function("stayWires", &WireState::stay_wires)
      .function("ports", &WireState::ports)
      .function("portsOfPole", &WireState::ports_of_pole)
      .function("unownedPorts", &WireState::unowned_ports)
      .function("spansOfPole", &WireState::spans_of_pole)
      .function("spanById", &WireState::span_by_id)
      .function("spans", &WireState::spans)
      .function("sceneListChanges", &WireState::scene_list_changes)
      .function("supportNodes", &WireState::support_nodes)
      .function("backboneEdges", &WireState::backbone_edges)
      .function("configureModelAssemblies", &WireState::configure_model_assemblies)
      .function("poleCount", &WireState::pole_count)
      .function("pole", &WireState::pole)
      .function("portCount", &WireState::port_count)
      .function("port", &WireState::port)
      .function("spanCount", &WireState::span_count)
      .function("span", &WireState::span)
      .function("spanLayout", &WireState::span_layout)
      .function("supportNodeCount", &WireState::support_node_count)
      .function("supportNode", &WireState::support_node)
      .function("backboneEdgeCount", &WireState::backbone_edge_count)
      .function("backboneEdge", &WireState::backbone_edge)
      .function("clearPoleOrientationOverride", &WireState::clear_pole_orientation_override)
      .function("clearSpanSocketOverride", &WireState::clear_span_socket_override)
      .function("clearSpanBranchDownOverride", &WireState::clear_span_branch_down_override)
      .function("bundleTemplateCount", &WireState::bundle_template_count)
      .function("bundleTemplate", &WireState::bundle_template)
      .function("updateBundleTemplate", &WireState::update_bundle_template)
      .function("updateBackboneBundlePlacement", &WireState::update_backbone_bundle_placement)
      .function("applyRelatedPoleType", &WireState::apply_related_pole_type)
      .function("resolveDefaultBundlePlacement", &WireState::resolve_default_bundle_placement)
      .function("resolveRouteBundleVariation", &WireState::resolve_route_bundle_variation)
      .function("backboneBundleVariationForBundle", &WireState::backbone_bundle_variation_for_bundle)
      .function("backboneBundleVariation", &WireState::backbone_bundle_variation)
      .function("applyBackboneBundleVariation", &WireState::apply_backbone_bundle_variation)
      .function("cableTemplateCount", &WireState::cable_template_count)
      .function("cableTemplate", &WireState::cable_template)
      .function("updateCableTemplate", &WireState::update_cable_template)
      .function("poleTemplateCount", &WireState::pole_template_count)
      .function("poleTemplate", &WireState::pole_template)
      .function("updatePoleTemplate", &WireState::update_pole_template)
      .function("geometrySettings", &WireState::geometry_settings)
      .function("updateGeometrySettings", &WireState::update_geometry_settings)
      .function("layoutSettings", &WireState::layout_settings)
      .function("updateLayoutSettings", &WireState::update_layout_settings)
      .function("visualSettings", &WireState::visual_settings)
      .function("updateVisualSettings", &WireState::update_visual_settings)
      .function("variationSettings", &WireState::variation_settings)
      .function("updateVariationSettings", &WireState::update_variation_settings)
      .function("applyPoleTilt", &WireState::apply_pole_tilt)
      .function("resetSpanReferenceLengths", &WireState::reset_span_reference_lengths)
      .function("saveStateBytes", &WireState::save_state_bytes)
      .function("loadStateBytes", &WireState::load_state_bytes)
      .function("loadStateBytesWithModels", &WireState::load_state_bytes_with_models)
      .function("drawNearest", &WireState::draw_nearest)
      .function("pushUndoSnapshot", &WireState::push_undo_snapshot)
      .function("beginPreviewEdit", &WireState::begin_preview_edit)
      .function("cancelPreviewEdit", &WireState::cancel_preview_edit)
      .function("redoLastEdit", &WireState::redo_last_edit)
      .function("undoLastEdit", &WireState::undo_last_edit)
      .function("dropUndoSnapshot", &WireState::drop_undo_snapshot)
      .function("beginUndoStep", &WireState::begin_undo_step)
      .function("endUndoStep", &WireState::end_undo_step)
      .function("undoDepth", &WireState::undo_depth);
}
