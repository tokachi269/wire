#include "archive.hpp"

#include "../geometry/geometry.hpp"
#include "../lookup.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <initializer_list>
#include <iomanip>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string_view>
#include <unordered_map>

// Key names in this file are the current on-disk format, not the type names.
// The shared lateral layout is RoadLayoutTemplate in code and remains
// "section_template" in the archive.
namespace city::road::persistence {
namespace {

bool finite(double value) {
  return std::isfinite(value);
}

bool finite(Vec2d value) {
  return finite(value.x) && finite(value.y);
}

bool finite(const BezierSpan& span) {
  return finite(span.p0) && finite(span.p1) && finite(span.p2) &&
         finite(span.p3);
}

bool finite(const SegmentShape& shape) {
  if (!finite(shape.start_handle) || !finite(shape.end_handle)) return false;
  return std::all_of(shape.internal_knots.begin(), shape.internal_knots.end(),
                     [](const SegmentKnot& knot) {
                       return finite(knot.position) && finite(knot.handle_in) &&
                              finite(knot.handle_out);
                     });
}

template <typename Rows>
std::vector<const typename Rows::value_type*> pointers_to(const Rows& rows) {
  std::vector<const typename Rows::value_type*> found{};
  found.reserve(rows.size());
  for (const auto& row : rows) found.push_back(&row);
  return found;
}

std::string double_text(double value) {
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(std::numeric_limits<double>::max_digits10)
         << value;
  return stream.str();
}

class ArchiveWriter {
public:
  void UInt(std::string_view key, std::uint64_t value) {
    out_ << key << '=' << value << '\n';
  }
  void Int(std::string_view key, int value) {
    out_ << key << '=' << value << '\n';
  }
  void Double(std::string_view key, double value) {
    out_ << key << '=' << double_text(value) << '\n';
  }
  [[nodiscard]] std::string Finish() const { return out_.str(); }

private:
  std::ostringstream out_{};
};

std::optional<std::uint64_t> parse_u64(std::string_view text) {
  std::uint64_t value = 0;
  const char* first = text.data();
  const char* last = text.data() + text.size();
  const std::from_chars_result result = std::from_chars(first, last, value);
  if (result.ec != std::errc{} || result.ptr != last) return std::nullopt;
  return value;
}

std::optional<int> parse_int(std::string_view text) {
  int value = 0;
  const char* first = text.data();
  const char* last = text.data() + text.size();
  const std::from_chars_result result = std::from_chars(first, last, value);
  if (result.ec != std::errc{} || result.ptr != last) return std::nullopt;
  return value;
}

// A town holds tens of thousands of these, and a stream for each took most of
// the time to open it.
std::optional<double> parse_double(std::string_view text) {
  std::array<char, 64> digits{};
  if (text.empty() || text.size() >= digits.size() ||
      text.find_first_not_of("0123456789+-.eE") != std::string_view::npos)
    return std::nullopt;
  std::ranges::copy(text, digits.begin());
  char* end = nullptr;
  const double value = std::strtod(digits.data(), &end);
  if (end != digits.data() + text.size() || !finite(value)) return std::nullopt;
  return value;
}

// Reads from `text`, which has to outlive it.
class ArchiveReader {
public:
  explicit ArchiveReader(std::string_view text) {
    fields_.reserve(static_cast<std::size_t>(std::ranges::count(text, '\n')) + 1);
    while (!text.empty()) {
      const std::size_t length = std::min(text.find('\n'), text.size());
      const std::string_view line = text.substr(0, length);
      text.remove_prefix(std::min(length + 1, text.size()));
      if (line.empty()) continue;
      const std::size_t eq = line.find('=');
      if (eq == std::string_view::npos || eq == 0) {
        error_ = "road archive line lacks key";
        return;
      }
      if (!fields_.emplace(line.substr(0, eq), Field{line.substr(eq + 1)}).second) {
        error_ = "duplicate road archive key";
        return;
      }
    }
  }

  Result<bool> Status() const {
    if (!error_.empty()) return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, error_);
    return Result<bool>::Ok(true);
  }

  Result<std::string> RequireString(const std::string& key) {
    const Result<std::string_view> text = Require(key);
    return text.ok ? Result<std::string>::Ok(std::string(text.value))
                   : Result<std::string>::Fail(text.failure_category, text.error);
  }

  bool Has(const std::string& key) const { return fields_.contains(key); }

  Result<std::uint64_t> RequireU64(const std::string& key) {
    const Result<std::string_view> text = Require(key);
    if (!text.ok) return Result<std::uint64_t>::Fail(text.failure_category, text.error);
    std::optional<std::uint64_t> parsed = parse_u64(text.value);
    if (!parsed.has_value()) {
      return Result<std::uint64_t>::Fail(CommitFailureCategory::kInvalidInput,
                                         "invalid integer road archive key: " + key);
    }
    return Result<std::uint64_t>::Ok(*parsed);
  }

  Result<int> RequireInt(const std::string& key) {
    const Result<std::string_view> text = Require(key);
    if (!text.ok) return Result<int>::Fail(text.failure_category, text.error);
    std::optional<int> parsed = parse_int(text.value);
    if (!parsed.has_value()) {
      return Result<int>::Fail(CommitFailureCategory::kInvalidInput,
                               "invalid enum road archive key: " + key);
    }
    return Result<int>::Ok(*parsed);
  }

  Result<double> RequireDouble(const std::string& key) {
    const Result<std::string_view> text = Require(key);
    if (!text.ok) return Result<double>::Fail(text.failure_category, text.error);
    std::optional<double> parsed = parse_double(text.value);
    if (!parsed.has_value()) {
      return Result<double>::Fail(CommitFailureCategory::kInvalidInput,
                                  "invalid double road archive key: " + key);
    }
    return Result<double>::Ok(*parsed);
  }

  Result<bool> Finish() const {
    for (const auto& [key, field] : fields_) {
      if (!field.used) {
        return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                  "unknown road archive key: " + std::string(key));
      }
    }
    return Result<bool>::Ok(true);
  }

private:
  struct Field {
    std::string_view text{};
    bool used = false;
  };

  Result<std::string_view> Require(const std::string& key) {
    const auto found = fields_.find(key);
    if (found == fields_.end()) {
      return Result<std::string_view>::Fail(CommitFailureCategory::kInvalidInput,
                                            "missing road archive key: " + key);
    }
    found->second.used = true;
    return Result<std::string_view>::Ok(found->second.text);
  }

  std::unordered_map<std::string_view, Field> fields_{};
  std::string error_{};
};

template <typename Enum>
Result<Enum> enum_value(ArchiveReader& reader, const std::string& key,
                        int min_value, int max_value) {
  Result<int> parsed = reader.RequireInt(key);
  if (!parsed.ok) return Result<Enum>::Fail(parsed.failure_category, parsed.error);
  if (parsed.value < min_value || parsed.value > max_value) {
    return Result<Enum>::Fail(CommitFailureCategory::kInvalidInput,
                              "enum road archive key is out of range: " + key);
  }
  return Result<Enum>::Ok(static_cast<Enum>(parsed.value));
}

Result<Vec2d> vec2(ArchiveReader& reader, const std::string& prefix) {
  Result<double> x = reader.RequireDouble(prefix + ".x");
  Result<double> y = reader.RequireDouble(prefix + ".y");
  if (!x.ok) return Result<Vec2d>::Fail(x.failure_category, x.error);
  if (!y.ok) return Result<Vec2d>::Fail(y.failure_category, y.error);
  return Result<Vec2d>::Ok(Vec2d{x.value, y.value});
}

void write_vec2(ArchiveWriter& writer, const std::string& prefix, Vec2d value) {
  writer.Double(prefix + ".x", value.x);
  writer.Double(prefix + ".y", value.y);
}

void write_span(ArchiveWriter& writer, const std::string& prefix,
                const BezierSpan& span) {
  write_vec2(writer, prefix + ".p0", span.p0);
  write_vec2(writer, prefix + ".p1", span.p1);
  write_vec2(writer, prefix + ".p2", span.p2);
  write_vec2(writer, prefix + ".p3", span.p3);
}

Result<BezierSpan> read_span(ArchiveReader& reader, const std::string& prefix) {
  Result<Vec2d> p0 = vec2(reader, prefix + ".p0");
  Result<Vec2d> p1 = vec2(reader, prefix + ".p1");
  Result<Vec2d> p2 = vec2(reader, prefix + ".p2");
  Result<Vec2d> p3 = vec2(reader, prefix + ".p3");
  if (!p0.ok) return Result<BezierSpan>::Fail(p0.failure_category, p0.error);
  if (!p1.ok) return Result<BezierSpan>::Fail(p1.failure_category, p1.error);
  if (!p2.ok) return Result<BezierSpan>::Fail(p2.failure_category, p2.error);
  if (!p3.ok) return Result<BezierSpan>::Fail(p3.failure_category, p3.error);
  return Result<BezierSpan>::Ok(BezierSpan{p0.value, p1.value, p2.value, p3.value});
}

void write_approach_key(ArchiveWriter& writer, const std::string& prefix,
                        ApproachKey key) {
  writer.UInt(prefix + ".node_id", key.node_id);
  writer.UInt(prefix + ".segment_id", key.segment_id);
  writer.Int(prefix + ".endpoint_role", static_cast<int>(key.endpoint_role));
}

Result<ApproachKey> read_approach_key(ArchiveReader& reader,
                                      const std::string& prefix) {
  Result<std::uint64_t> node_id = reader.RequireU64(prefix + ".node_id");
  Result<std::uint64_t> segment_id = reader.RequireU64(prefix + ".segment_id");
  Result<EndpointRole> endpoint_role =
      enum_value<EndpointRole>(reader, prefix + ".endpoint_role", 0, 1);
  if (!node_id.ok) return Result<ApproachKey>::Fail(node_id.failure_category, node_id.error);
  if (!segment_id.ok) return Result<ApproachKey>::Fail(segment_id.failure_category, segment_id.error);
  if (!endpoint_role.ok) return Result<ApproachKey>::Fail(endpoint_role.failure_category, endpoint_role.error);
  return Result<ApproachKey>::Ok(ApproachKey{node_id.value, segment_id.value,
                                             endpoint_role.value});
}

void write_lane_endpoint_key(ArchiveWriter& writer, const std::string& prefix,
                             LaneEndpointKey key) {
  writer.UInt(prefix + ".segment_id", key.segment_id);
  writer.UInt(prefix + ".lane_id", key.lane_id);
  writer.Int(prefix + ".endpoint_role", static_cast<int>(key.endpoint_role));
}

Result<LaneEndpointKey> read_lane_endpoint_key(ArchiveReader& reader,
                                                const std::string& prefix) {
  Result<std::uint64_t> segment_id = reader.RequireU64(prefix + ".segment_id");
  Result<std::uint64_t> lane_id = reader.RequireU64(prefix + ".lane_id");
  Result<EndpointRole> endpoint_role =
      enum_value<EndpointRole>(reader, prefix + ".endpoint_role", 0, 1);
  if (!segment_id.ok) return Result<LaneEndpointKey>::Fail(segment_id.failure_category, segment_id.error);
  if (!lane_id.ok) return Result<LaneEndpointKey>::Fail(lane_id.failure_category, lane_id.error);
  if (!endpoint_role.ok) return Result<LaneEndpointKey>::Fail(endpoint_role.failure_category, endpoint_role.error);
  return Result<LaneEndpointKey>::Ok(
      LaneEndpointKey{segment_id.value, lane_id.value, endpoint_role.value});
}

void write_boundary_endpoint_key(ArchiveWriter& writer, const std::string& prefix,
                                 BoundaryEndpointKey key) {
  writer.UInt(prefix + ".segment_id", key.segment_id);
  writer.UInt(prefix + ".boundary_id", key.boundary_id);
  writer.Int(prefix + ".endpoint_role", static_cast<int>(key.endpoint_role));
}

Result<BoundaryEndpointKey> read_boundary_endpoint_key(
    ArchiveReader& reader, const std::string& prefix) {
  Result<std::uint64_t> segment_id = reader.RequireU64(prefix + ".segment_id");
  Result<std::uint64_t> boundary_id = reader.RequireU64(prefix + ".boundary_id");
  Result<EndpointRole> endpoint_role =
      enum_value<EndpointRole>(reader, prefix + ".endpoint_role", 0, 1);
  if (!segment_id.ok) return Result<BoundaryEndpointKey>::Fail(segment_id.failure_category, segment_id.error);
  if (!boundary_id.ok) return Result<BoundaryEndpointKey>::Fail(boundary_id.failure_category, boundary_id.error);
  if (!endpoint_role.ok) return Result<BoundaryEndpointKey>::Fail(endpoint_role.failure_category, endpoint_role.error);
  return Result<BoundaryEndpointKey>::Ok(
      BoundaryEndpointKey{segment_id.value, boundary_id.value, endpoint_role.value});
}

void write_line_paint(ArchiveWriter& writer, const std::string& prefix,
                      const LinePaint& paint) {
  writer.Double(prefix + ".width_m", paint.width_m);
  writer.Double(prefix + ".dash_m", paint.dash_m);
  writer.Double(prefix + ".gap_m", paint.gap_m);
  writer.Double(prefix + ".pair_gap_m", paint.pair_gap_m);
}

// Lines were once saved without their size. Such an archive opens with the
// sizes it was drawn with.
LinePaint paint_before_sizes(MarkingStyleId style) {
  if (style == builtin_marking_styles::kCenterLine) return {0.20};
  if (style == builtin_marking_styles::kStopLine) return {0.16};
  if (style == builtin_marking_styles::kCrosswalk) return {0.35};
  return {0.15};
}

void write_area_ring(ArchiveWriter& writer, const std::string& prefix, const AreaRing& ring) {
  writer.UInt(prefix + ".edge_template", ring.edge_template);
  writer.Int(prefix + ".edge_side", static_cast<int>(ring.edge_side));
  writer.UInt(prefix + ".point.count", ring.points.size());
  for (std::size_t i = 0; i < ring.points.size(); ++i) {
    const AreaPoint& point = ring.points[i];
    const std::string at = prefix + ".point." + std::to_string(i);
    write_vec2(writer, at + ".position", point.position);
    writer.Double(at + ".radius_m", point.radius_m);
    writer.UInt(at + ".mouth.count", point.mouths.size());
    for (std::size_t j = 0; j < point.mouths.size(); ++j)
      writer.UInt(at + ".mouth." + std::to_string(j), point.mouths[j]);
    const AreaBays& bays = point.bays;
    writer.Int(at + ".bays.kind", static_cast<int>(bays.kind));
    if (bays.kind == AreaBayKind::kNone) continue;
    writer.UInt(at + ".bays.count", bays.count);
    writer.Double(at + ".bays.start_m", bays.start_m);
    writer.Double(at + ".bays.length_m", bays.length_m);
    writer.Double(at + ".bays.width_m", bays.width_m);
    writer.Double(at + ".bays.angle_rad", bays.angle_rad);
    writer.UInt(at + ".bays.reversed", bays.reversed ? 1 : 0);
    writer.UInt(at + ".bays.style_id", bays.style_id.value);
    write_line_paint(writer, at + ".bays.line", bays.paint);
  }
}

JunctionPaint junction_paint_before_sizes() {
  return {builtin_marking_styles::kStopLine, builtin_marking_styles::kCrosswalk,
          0.16, 0.27, 2.0, 0.6, 2.8, 0.35, 0.35};
}

Result<bool> read_doubles(
    ArchiveReader& reader, const std::string& prefix,
    std::initializer_list<std::pair<const char*, double*>> fields) {
  for (const auto& [key, target] : fields) {
    const Result<double> value = reader.RequireDouble(prefix + key);
    if (!value.ok)
      return Result<bool>::Fail(value.failure_category, value.error);
    *target = value.value;
  }
  return Result<bool>::Ok(true);
}

Result<LinePaint> read_line_paint(ArchiveReader& reader,
                                  const std::string& prefix, bool drawn,
                                  MarkingStyleId style) {
  if (!reader.Has(prefix + ".width_m"))
    return Result<LinePaint>::Ok(drawn ? paint_before_sizes(style) : LinePaint{});
  LinePaint paint{};
  const Result<bool> read =
      read_doubles(reader, prefix,
                   {{".width_m", &paint.width_m},
                    {".dash_m", &paint.dash_m},
                    {".gap_m", &paint.gap_m},
                    {".pair_gap_m", &paint.pair_gap_m}});
  if (!read.ok) return Result<LinePaint>::Fail(read.failure_category, read.error);
  return Result<LinePaint>::Ok(paint);
}

Result<std::size_t> count_value(ArchiveReader& reader, const std::string& key) {
  const Result<std::uint64_t> count = reader.RequireU64(key);
  if (!count.ok) return Result<std::size_t>::Fail(count.failure_category, count.error);
  return Result<std::size_t>::Ok(static_cast<std::size_t>(count.value));
}

Result<AreaRing> read_area_ring(ArchiveReader& reader, const std::string& prefix) {
  using Out = Result<AreaRing>;
  const auto fail = [](const auto& read) { return Out::Fail(read.failure_category, read.error); };
  AreaRing ring{};
  const Result<std::uint64_t> section = reader.RequireU64(prefix + ".edge_template");
  if (!section.ok) return fail(section);
  ring.edge_template = section.value;
  const Result<RoadSide> side = enum_value<RoadSide>(reader, prefix + ".edge_side", 0, 1);
  if (!side.ok) return fail(side);
  ring.edge_side = side.value;
  const Result<std::size_t> count = count_value(reader, prefix + ".point.count");
  if (!count.ok) return fail(count);
  for (std::size_t i = 0; i < count.value; ++i) {
    const std::string at = prefix + ".point." + std::to_string(i);
    AreaPoint point{};
    const Result<Vec2d> position = vec2(reader, at + ".position");
    if (!position.ok) return fail(position);
    point.position = position.value;
    const Result<double> radius = reader.RequireDouble(at + ".radius_m");
    if (!radius.ok) return fail(radius);
    point.radius_m = radius.value;
    const Result<std::size_t> mouths = count_value(reader, at + ".mouth.count");
    if (!mouths.ok) return fail(mouths);
    for (std::size_t j = 0; j < mouths.value; ++j) {
      const Result<std::uint64_t> mouth = reader.RequireU64(at + ".mouth." + std::to_string(j));
      if (!mouth.ok) return fail(mouth);
      point.mouths.push_back(mouth.value);
    }
    AreaBays& bays = point.bays;
    const Result<AreaBayKind> kind = enum_value<AreaBayKind>(reader, at + ".bays.kind", 0, 3);
    if (!kind.ok) return fail(kind);
    bays.kind = kind.value;
    if (bays.kind != AreaBayKind::kNone) {
      const Result<std::size_t> places = count_value(reader, at + ".bays.count");
      if (!places.ok) return fail(places);
      bays.count = static_cast<std::uint32_t>(places.value);
      const Result<bool> sizes = read_doubles(reader, at + ".bays",
                                              {{".start_m", &bays.start_m},
                                               {".length_m", &bays.length_m},
                                               {".width_m", &bays.width_m},
                                               {".angle_rad", &bays.angle_rad}});
      if (!sizes.ok) return fail(sizes);
      const Result<std::uint64_t> reversed = reader.RequireU64(at + ".bays.reversed");
      if (!reversed.ok) return fail(reversed);
      bays.reversed = reversed.value == 1;
      const Result<std::uint64_t> style = reader.RequireU64(at + ".bays.style_id");
      if (!style.ok) return fail(style);
      bays.style_id = MarkingStyleId{style.value};
      const Result<LinePaint> paint = read_line_paint(reader, at + ".bays.line", true, bays.style_id);
      if (!paint.ok) return fail(paint);
      bays.paint = paint.value;
    }
    ring.points.push_back(std::move(point));
  }
  return Out::Ok(std::move(ring));
}

void write_junction_paint(ArchiveWriter& writer, const std::string& prefix,
                          const JunctionPaint& paint) {
  writer.UInt(prefix + ".stop_line_style_id", paint.stop_line_style.value);
  writer.UInt(prefix + ".crosswalk_style_id", paint.crosswalk_style.value);
  writer.Double(prefix + ".stop_line_width_m", paint.stop_line_width_m);
  writer.Double(prefix + ".stop_line_from_mouth_m", paint.stop_line_from_mouth_m);
  writer.Double(prefix + ".stop_line_before_crosswalk_m",
                paint.stop_line_before_crosswalk_m);
  writer.Double(prefix + ".crosswalk_from_mouth_m", paint.crosswalk_from_mouth_m);
  writer.Double(prefix + ".crosswalk_depth_m", paint.crosswalk_depth_m);
  writer.Double(prefix + ".stripe_width_m", paint.stripe_width_m);
  writer.Double(prefix + ".stripe_gap_m", paint.stripe_gap_m);
}

Result<JunctionPaint> read_junction_paint(ArchiveReader& reader,
                                          const std::string& prefix) {
  using Out = Result<JunctionPaint>;
  if (!reader.Has(prefix + ".stop_line_style_id"))
    return Out::Ok(junction_paint_before_sizes());
  JunctionPaint paint{};
  for (const auto& [key, style] :
       {std::pair{".stop_line_style_id", &paint.stop_line_style},
        std::pair{".crosswalk_style_id", &paint.crosswalk_style}}) {
    const Result<std::uint64_t> value = reader.RequireU64(prefix + key);
    if (!value.ok) return Out::Fail(value.failure_category, value.error);
    style->value = value.value;
  }
  const Result<bool> read = read_doubles(
      reader, prefix,
      {{".stop_line_width_m", &paint.stop_line_width_m},
       {".stop_line_from_mouth_m", &paint.stop_line_from_mouth_m},
       {".stop_line_before_crosswalk_m", &paint.stop_line_before_crosswalk_m},
       {".crosswalk_from_mouth_m", &paint.crosswalk_from_mouth_m},
       {".crosswalk_depth_m", &paint.crosswalk_depth_m},
       {".stripe_width_m", &paint.stripe_width_m},
       {".stripe_gap_m", &paint.stripe_gap_m}});
  if (!read.ok) return Out::Fail(read.failure_category, read.error);
  return Out::Ok(paint);
}

void write_marking_owner(ArchiveWriter& writer, const std::string& prefix,
                         MarkingOwner owner) {
  writer.Int(prefix + ".kind", static_cast<int>(owner.kind));
  writer.UInt(prefix + ".segment_id", owner.segment_id);
  writer.UInt(prefix + ".node_id", owner.node_id);
  writer.UInt(prefix + ".manual_id", owner.manual_id);
}

Result<MarkingOwner> read_marking_owner(ArchiveReader& reader,
                                        const std::string& prefix) {
  Result<MarkingOwner::Kind> kind =
      enum_value<MarkingOwner::Kind>(reader, prefix + ".kind", 0, 2);
  Result<std::uint64_t> segment_id = reader.RequireU64(prefix + ".segment_id");
  Result<std::uint64_t> node_id = reader.RequireU64(prefix + ".node_id");
  Result<std::uint64_t> manual_id = reader.RequireU64(prefix + ".manual_id");
  if (!kind.ok) return Result<MarkingOwner>::Fail(kind.failure_category, kind.error);
  if (!segment_id.ok) return Result<MarkingOwner>::Fail(segment_id.failure_category, segment_id.error);
  if (!node_id.ok) return Result<MarkingOwner>::Fail(node_id.failure_category, node_id.error);
  if (!manual_id.ok) return Result<MarkingOwner>::Fail(manual_id.failure_category, manual_id.error);
  return Result<MarkingOwner>::Ok(
      MarkingOwner{kind.value, segment_id.value, node_id.value, manual_id.value});
}

void write_auto_marking_key(ArchiveWriter& writer, const std::string& prefix,
                            const AutoMarkingKey& key) {
  write_marking_owner(writer, prefix + ".owner", key.owner);
  writer.Int(prefix + ".role", static_cast<int>(key.role));
  writer.Int(prefix + ".track.has_value", key.track.has_value() ? 1 : 0);
  if (key.track.has_value()) {
    writer.UInt(prefix + ".track.segment_id", key.track->segment_id);
    writer.UInt(prefix + ".track.boundary_id", key.track->boundary_id);
    writer.Int(prefix + ".track.role", static_cast<int>(key.track->role));
  }
  writer.Int(prefix + ".approach.has_value", key.approach.has_value() ? 1 : 0);
  if (key.approach.has_value()) {
    write_approach_key(writer, prefix + ".approach", *key.approach);
  }
}

Result<AutoMarkingKey> read_auto_marking_key(ArchiveReader& reader,
                                             const std::string& prefix) {
  Result<MarkingOwner> owner = read_marking_owner(reader, prefix + ".owner");
  Result<MarkingRole> role = enum_value<MarkingRole>(reader, prefix + ".role", 0, 5);
  Result<int> track_has = reader.RequireInt(prefix + ".track.has_value");
  Result<int> approach_has = reader.RequireInt(prefix + ".approach.has_value");
  if (!owner.ok) return Result<AutoMarkingKey>::Fail(owner.failure_category, owner.error);
  if (!role.ok) return Result<AutoMarkingKey>::Fail(role.failure_category, role.error);
  if (!track_has.ok) return Result<AutoMarkingKey>::Fail(track_has.failure_category, track_has.error);
  if (!approach_has.ok) return Result<AutoMarkingKey>::Fail(approach_has.failure_category, approach_has.error);
  if ((track_has.value != 0 && track_has.value != 1) ||
      (approach_has.value != 0 && approach_has.value != 1)) {
    return Result<AutoMarkingKey>::Fail(CommitFailureCategory::kInvalidInput,
                                        "auto marking key optional flag is invalid");
  }
  AutoMarkingKey key{};
  key.owner = owner.value;
  key.role = role.value;
  if (track_has.value == 1) {
    Result<std::uint64_t> segment_id = reader.RequireU64(prefix + ".track.segment_id");
    Result<std::uint64_t> boundary_id = reader.RequireU64(prefix + ".track.boundary_id");
    Result<MarkingRole> track_role =
        enum_value<MarkingRole>(reader, prefix + ".track.role", 0, 5);
    if (!segment_id.ok) return Result<AutoMarkingKey>::Fail(segment_id.failure_category, segment_id.error);
    if (!boundary_id.ok) return Result<AutoMarkingKey>::Fail(boundary_id.failure_category, boundary_id.error);
    if (!track_role.ok) return Result<AutoMarkingKey>::Fail(track_role.failure_category, track_role.error);
    key.track = MarkingTrackKey{segment_id.value, boundary_id.value, track_role.value};
  }
  if (approach_has.value == 1) {
    Result<ApproachKey> approach = read_approach_key(reader, prefix + ".approach");
    if (!approach.ok) return Result<AutoMarkingKey>::Fail(approach.failure_category, approach.error);
    key.approach = approach.value;
  }
  return Result<AutoMarkingKey>::Ok(key);
}

} // namespace

Result<std::string> SaveRoad(const SavedRoadGraph& graph,
                             std::uint64_t next_id) {
  Result<bool> valid = ValidateAuthoritativeGraph(graph, next_id);
  if (!valid.ok) return Result<std::string>::Fail(valid.failure_category, valid.error);
  ArchiveWriter writer{};
  writer.UInt("next_id", next_id);

  const auto sections = pointers_to(graph.layout_templates);
  writer.UInt("section_template.count", sections.size());
  for (std::size_t i = 0; i < sections.size(); ++i) {
    const RoadLayoutTemplate& section = *sections[i];
    const std::string prefix = "section_template." + std::to_string(i);
    writer.UInt(prefix + ".id", section.id);
    writer.Int(prefix + ".road_class", static_cast<int>(section.road_class));
    writer.Double(prefix + ".alignment_offset_from_left_m",
                  section.alignment_offset_from_left_m);
    write_junction_paint(writer, prefix + ".junction_paint",
                         section.junction_paint);
    writer.UInt(prefix + ".strip.count", section.strips.size());
    for (std::size_t j = 0; j < section.strips.size(); ++j) {
      const RoadLayoutStrip& strip = section.strips[j];
      const std::string strip_prefix =
          prefix + ".strip." + std::to_string(j);
      writer.UInt(strip_prefix + ".id", strip.id);
      writer.Int(strip_prefix + ".function",
                 static_cast<int>(strip.function));
      writer.Double(strip_prefix + ".width_m", strip.width_m);
      writer.Double(strip_prefix + ".cross_slope", strip.cross_slope);
      writer.UInt(strip_prefix + ".style_id", strip.style_id.value);
      for (const auto& [side_key, side] :
           {std::pair{std::string_view{"left"}, strip.side_marking.left},
            std::pair{std::string_view{"right"}, strip.side_marking.right}}) {
        const std::string side_prefix =
            strip_prefix + ".side_marking." + std::string(side_key);
        writer.Int(side_prefix + ".enabled", side.enabled ? 1 : 0);
        writer.Int(side_prefix + ".role", static_cast<int>(side.role));
        writer.UInt(side_prefix + ".style_id", side.style_id.value);
        writer.Int(side_prefix + ".placement", static_cast<int>(side.placement));
        write_line_paint(writer, side_prefix, side.paint);
      }
    }
    writer.UInt(prefix + ".lane_band.count", section.lane_bands.size());
    for (std::size_t j = 0; j < section.lane_bands.size(); ++j) {
      const LaneBand& lane = section.lane_bands[j];
      const std::string lane_prefix =
          prefix + ".lane_band." + std::to_string(j);
      writer.UInt(lane_prefix + ".id", lane.id);
      writer.UInt(lane_prefix + ".surface_strip_id", lane.surface_strip_id);
      writer.Double(lane_prefix + ".lateral_start_m", lane.lateral_start_m);
      writer.Double(lane_prefix + ".lateral_end_m", lane.lateral_end_m);
      writer.Int(lane_prefix + ".direction", static_cast<int>(lane.direction));
    }
    writer.UInt(prefix + ".boundary.count", section.boundaries.size());
    for (std::size_t j = 0; j < section.boundaries.size(); ++j) {
      const BoundaryProfile& boundary = section.boundaries[j];
      const std::string boundary_prefix =
          prefix + ".boundary." + std::to_string(j);
      writer.UInt(boundary_prefix + ".boundary_id", boundary.boundary_id);
      writer.Int(boundary_prefix + ".role", static_cast<int>(boundary.role));
      writer.UInt(boundary_prefix + ".point.count", boundary.contour.size());
      for (std::size_t k = 0; k < boundary.contour.size(); ++k) {
        const std::string point_prefix =
            boundary_prefix + ".point." + std::to_string(k);
        writer.Double(point_prefix + ".lateral_m", boundary.contour[k].lateral_m);
        writer.Double(point_prefix + ".height_m", boundary.contour[k].height_m);
      }
      writer.UInt(boundary_prefix + ".segment_style.count",
                  boundary.segment_styles.size());
      for (std::size_t k = 0; k < boundary.segment_styles.size(); ++k) {
        writer.UInt(boundary_prefix + ".segment_style." + std::to_string(k),
                    boundary.segment_styles[k].value);
      }
      writer.Int(boundary_prefix + ".marking.enabled",
                 boundary.marking.enabled ? 1 : 0);
      writer.Int(boundary_prefix + ".marking.role",
                 static_cast<int>(boundary.marking.role));
      writer.UInt(boundary_prefix + ".marking.style_id",
                  boundary.marking.style_id.value);
      writer.Int(boundary_prefix + ".marking.placement",
                 static_cast<int>(boundary.marking.placement));
      write_line_paint(writer, boundary_prefix + ".marking",
                       boundary.marking.paint);
    }
  }

  const auto transitions = pointers_to(graph.transitions);
  writer.UInt("transition.count", transitions.size());
  for (std::size_t i = 0; i < transitions.size(); ++i) {
    const RoadLayoutTransition& transition = *transitions[i];
    const std::string prefix = "transition." + std::to_string(i);
    writer.UInt(prefix + ".id", transition.id);
    writer.UInt(prefix + ".from_template", transition.from_template);
    writer.UInt(prefix + ".to_template", transition.to_template);
    writer.Int(prefix + ".start.kind", static_cast<int>(transition.start.kind));
    writer.Double(prefix + ".start.value", transition.start.value);
    writer.Int(prefix + ".end.kind", static_cast<int>(transition.end.kind));
    writer.Double(prefix + ".end.value", transition.end.value);
    writer.Int(prefix + ".anchor", static_cast<int>(transition.anchor));
    writer.UInt(prefix + ".anchor_boundary_id",
                transition.anchor_boundary_id);
    std::vector<RoadLayoutTransitionRule> rules = transition.rules;
    std::sort(rules.begin(), rules.end(), [](const auto& a, const auto& b) {
      return a.strip_id < b.strip_id;
    });
    writer.UInt(prefix + ".rule.count", rules.size());
    for (std::size_t j = 0; j < rules.size(); ++j) {
      const std::string rule_prefix = prefix + ".rule." + std::to_string(j);
      writer.UInt(rule_prefix + ".strip_id", rules[j].strip_id);
      writer.Int(rule_prefix + ".action", static_cast<int>(rules[j].action));
    }
  }

  const auto nodes = pointers_to(graph.nodes);
  writer.UInt("node.count", nodes.size());
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    const RoadNode& node = *nodes[i];
    const std::string prefix = "node." + std::to_string(i);
    writer.UInt(prefix + ".id", node.id);
    write_vec2(writer, prefix + ".position", node.position);
    writer.Double(prefix + ".elevation_m", node.elevation_m);
    writer.UInt(prefix + ".follows_ground", node.follows_ground ? 1 : 0);
  }

  const auto policies = pointers_to(graph.connection_policy_overrides);
  writer.UInt("connection_policy_override.count", policies.size());
  for (std::size_t i = 0; i < policies.size(); ++i) {
    const NodeConnectionPolicyOverride& policy = *policies[i];
    const std::string prefix =
        "connection_policy_override." + std::to_string(i);
    writer.UInt(prefix + ".id", policy.id);
    writer.UInt(prefix + ".node_id", policy.node_id);
    writer.Int(prefix + ".policy", static_cast<int>(policy.policy));
  }

  std::vector<const ApproachGeometryOverride*> approach_overrides{};
  approach_overrides.reserve(graph.approach_geometry_overrides.size());
  for (const ApproachGeometryOverride& override : graph.approach_geometry_overrides) {
    if (override != ApproachGeometryOverride{override.key}) {
      approach_overrides.push_back(&override);
    }
  }
  writer.UInt("approach_geometry_override.count", approach_overrides.size());
  for (std::size_t i = 0; i < approach_overrides.size(); ++i) {
    const ApproachGeometryOverride& override = *approach_overrides[i];
    const std::string prefix = "approach_geometry_override." + std::to_string(i);
    write_approach_key(writer, prefix, override.key);
    writer.Int(prefix + ".setback.mode", override.setback_m.has_value ? 1 : 0);
    if (override.setback_m.has_value) writer.Double(prefix + ".setback.value", override.setback_m.value);
    writer.Int(prefix + ".lateral_shift.mode", override.lateral_shift_m.has_value ? 1 : 0);
    if (override.lateral_shift_m.has_value) {
      writer.Double(prefix + ".lateral_shift.value", override.lateral_shift_m.value);
    }
    if (override.left_corner != CornerCut::kAuto)
      writer.Int(prefix + ".left_corner", static_cast<int>(override.left_corner));
    if (override.passes) writer.Int(prefix + ".passes", 1);
  }

  std::vector<const AutoMarkingOverride*> auto_marking_overrides{};
  auto_marking_overrides.reserve(graph.auto_marking_overrides.size());
  for (const AutoMarkingOverride& override : graph.auto_marking_overrides) {
    if (override.suppressed) auto_marking_overrides.push_back(&override);
  }
  writer.UInt("auto_marking_override.count", auto_marking_overrides.size());
  for (std::size_t i = 0; i < auto_marking_overrides.size(); ++i) {
    const AutoMarkingOverride& override = *auto_marking_overrides[i];
    const std::string prefix = "auto_marking_override." + std::to_string(i);
    write_auto_marking_key(writer, prefix + ".key", override.key);
    writer.Int(prefix + ".suppressed", override.suppressed ? 1 : 0);
  }

  const auto junction_marking_overrides =
      pointers_to(graph.junction_marking_overrides);
  writer.UInt("junction_marking_override.count",
              junction_marking_overrides.size());
  for (std::size_t i = 0; i < junction_marking_overrides.size(); ++i) {
    const JunctionMarkingOverride& override = *junction_marking_overrides[i];
    const std::string prefix =
        "junction_marking_override." + std::to_string(i);
    writer.UInt(prefix + ".id", override.id);
    writer.UInt(prefix + ".node_id", override.node_id);
    write_approach_key(writer, prefix + ".source.approach",
                       override.source.approach);
    writer.UInt(prefix + ".source.boundary_id", override.source.boundary_id);
    writer.Int(prefix + ".source.role", static_cast<int>(override.source.role));
    writer.Int(prefix + ".action", static_cast<int>(override.action));
    writer.Int(prefix + ".target.has_value", override.target.has_value() ? 1 : 0);
    if (override.target.has_value()) {
      write_approach_key(writer, prefix + ".target.approach",
                         override.target->approach);
      writer.UInt(prefix + ".target.boundary_id", override.target->boundary_id);
      writer.Int(prefix + ".target.role", static_cast<int>(override.target->role));
    }
  }

  const auto structures = pointers_to(graph.structures);
  writer.UInt("structure.count", structures.size());
  for (std::size_t i = 0; i < structures.size(); ++i) {
    const RoadStructure& item = *structures[i];
    const std::string prefix = "structure." + std::to_string(i);
    writer.UInt(prefix + ".id", item.id);
    writer.Int(prefix + ".kind", static_cast<int>(item.kind));
    writer.UInt(prefix + ".style_id", item.style_id.value);
    writer.Double(prefix + ".headroom_below_m", item.headroom_below_m);
    writer.Double(prefix + ".pier.spacing_m", item.piers.spacing_m);
    writer.Double(prefix + ".pier.column_width_m", item.piers.column_width_m);
    writer.Double(prefix + ".pier.clear_m", item.piers.clear_m);
    writer.Double(prefix + ".pier.reach_m", item.piers.reach_m);
    writer.UInt(prefix + ".point.count", item.contour.size());
    for (std::size_t j = 0; j < item.contour.size(); ++j) {
      const std::string point_prefix = prefix + ".point." + std::to_string(j);
      writer.Double(point_prefix + ".lateral_m", item.contour[j].lateral_m);
      writer.Double(point_prefix + ".height_m", item.contour[j].height_m);
    }
  }

  const auto segments = pointers_to(graph.segments);
  writer.UInt("segment.count", segments.size());
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const RoadSegment& segment = *segments[i];
    const std::string prefix = "segment." + std::to_string(i);
    writer.UInt(prefix + ".id", segment.id);
    writer.UInt(prefix + ".node_a", segment.node_a);
    writer.UInt(prefix + ".node_b", segment.node_b);
    writer.UInt(prefix + ".section_template", segment.layout_template);
    writer.UInt(prefix + ".transition", segment.transition.value_or(0));
    writer.Double(prefix + ".corner_radius_m", segment.corner_radius_m);
    writer.UInt(prefix + ".structure", segment.structure);
    if (segment.condition.laid_years) writer.Double(prefix + ".laid_years", *segment.condition.laid_years);
    if (segment.condition.dirt) writer.Double(prefix + ".dirt", *segment.condition.dirt);
    writer.Int(prefix + ".shape.intent", static_cast<int>(segment.shape.intent));
    write_vec2(writer, prefix + ".shape.start_handle", segment.shape.start_handle);
    write_vec2(writer, prefix + ".shape.end_handle", segment.shape.end_handle);
    writer.UInt(prefix + ".shape.knot.count",
                segment.shape.internal_knots.size());
    for (std::size_t j = 0; j < segment.shape.internal_knots.size(); ++j) {
      const SegmentKnot& knot = segment.shape.internal_knots[j];
      const std::string knot_prefix =
          prefix + ".shape.knot." + std::to_string(j);
      write_vec2(writer, knot_prefix + ".position", knot.position);
      write_vec2(writer, knot_prefix + ".handle_in", knot.handle_in);
      write_vec2(writer, knot_prefix + ".handle_out", knot.handle_out);
    }
    writer.UInt(prefix + ".grade_break.count", segment.grade_breaks.size());
    for (std::size_t j = 0; j < segment.grade_breaks.size(); ++j) {
      const std::string break_prefix =
          prefix + ".grade_break." + std::to_string(j);
      writer.Double(break_prefix + ".along", segment.grade_breaks[j].along);
      writer.Double(break_prefix + ".elevation_m",
                    segment.grade_breaks[j].elevation_m);
    }
  }

  const auto lane_connections = pointers_to(graph.lane_connections);
  writer.UInt("lane_connection.count", lane_connections.size());
  for (std::size_t i = 0; i < lane_connections.size(); ++i) {
    const LaneConnection& connection = *lane_connections[i];
    const std::string prefix = "lane_connection." + std::to_string(i);
    writer.UInt(prefix + ".id", connection.id);
    write_lane_endpoint_key(writer, prefix + ".source", connection.source);
    write_lane_endpoint_key(writer, prefix + ".target", connection.target);
    writer.Int(prefix + ".kind", static_cast<int>(connection.kind));
  }

  const auto boundary_continuations = pointers_to(graph.boundary_continuations);
  writer.UInt("boundary_continuation.count", boundary_continuations.size());
  for (std::size_t i = 0; i < boundary_continuations.size(); ++i) {
    const BoundaryContinuation& continuation = *boundary_continuations[i];
    const std::string prefix = "boundary_continuation." + std::to_string(i);
    writer.UInt(prefix + ".id", continuation.id);
    write_boundary_endpoint_key(writer, prefix + ".source", continuation.source);
    write_boundary_endpoint_key(writer, prefix + ".target", continuation.target);
    writer.Int(prefix + ".kind", static_cast<int>(continuation.kind));
  }

  const auto corridors = pointers_to(graph.corridors);
  writer.UInt("corridor.count", corridors.size());
  for (std::size_t i = 0; i < corridors.size(); ++i) {
    const RoadCorridor& corridor = *corridors[i];
    const std::string prefix = "corridor." + std::to_string(i);
    writer.UInt(prefix + ".id", corridor.id);
    writer.UInt(prefix + ".section_template_id", corridor.layout_template_id);
    writer.UInt(prefix + ".segment.count", corridor.segments.size());
    for (std::size_t j = 0; j < corridor.segments.size(); ++j) {
      const DirectedSegmentRef& ref = corridor.segments[j];
      const std::string ref_prefix =
          prefix + ".segment." + std::to_string(j);
      writer.UInt(ref_prefix + ".segment_id", ref.segment_id);
      writer.Int(ref_prefix + ".reversed", ref.reversed ? 1 : 0);
    }
  }

  const auto manual_lines = pointers_to(graph.manual_lines);
  writer.UInt("manual_line.count", manual_lines.size());
  for (std::size_t i = 0; i < manual_lines.size(); ++i) {
    const ManualLineMarking& marking = *manual_lines[i];
    const std::string prefix = "manual_line." + std::to_string(i);
    writer.UInt(prefix + ".id", marking.id);
    writer.UInt(prefix + ".owner_segment_id", marking.owner_segment_id);
    writer.UInt(prefix + ".style_id", marking.style_id.value);
    write_line_paint(writer, prefix, marking.paint);
    writer.UInt(prefix + ".path.span.count", marking.path.spans.size());
    for (std::size_t j = 0; j < marking.path.spans.size(); ++j) {
      write_span(writer, prefix + ".path.span." + std::to_string(j),
                 marking.path.spans[j]);
    }
  }

  const auto side_overrides = pointers_to(graph.side_overrides);
  writer.UInt("side_override.count", side_overrides.size());
  for (std::size_t i = 0; i < side_overrides.size(); ++i) {
    const SideOverride& item = *side_overrides[i];
    const std::string prefix = "side_override." + std::to_string(i);
    writer.UInt(prefix + ".id", item.id);
    writer.UInt(prefix + ".segment_id", item.segment_id);
    writer.Int(prefix + ".side", static_cast<int>(item.side));
    writer.Int(prefix + ".middle.kind", static_cast<int>(item.middle.kind));
    writer.Double(prefix + ".middle.value", item.middle.value);
    writer.Double(prefix + ".length_m", item.length_m);
    writer.Double(prefix + ".edge_step_m", item.edge_step_m);
    writer.Double(prefix + ".ramp_m", item.ramp_m);
    if (item.generated) writer.UInt(prefix + ".generated", 1);
  }

  const auto areas = pointers_to(graph.areas);
  writer.UInt("area.count", areas.size());
  for (std::size_t i = 0; i < areas.size(); ++i) {
    const std::string prefix = "area." + std::to_string(i);
    writer.UInt(prefix + ".id", areas[i]->id);
    writer.Double(prefix + ".elevation_m", areas[i]->elevation_m);
    write_area_ring(writer, prefix + ".outline", areas[i]->outline);
    writer.UInt(prefix + ".island.count", areas[i]->islands.size());
    for (std::size_t j = 0; j < areas[i]->islands.size(); ++j)
      write_area_ring(writer, prefix + ".island." + std::to_string(j), areas[i]->islands[j]);
  }

  const auto manual_areas = pointers_to(graph.manual_areas);
  writer.UInt("manual_area.count", manual_areas.size());
  for (std::size_t i = 0; i < manual_areas.size(); ++i) {
    const ManualAreaMarking& marking = *manual_areas[i];
    const std::string prefix = "manual_area." + std::to_string(i);
    writer.UInt(prefix + ".id", marking.id);
    writer.UInt(prefix + ".owner_segment_id", marking.owner_segment_id);
    write_vec2(writer, prefix + ".frame_origin", marking.frame_origin);
    writer.Double(prefix + ".rotation_rad", marking.rotation_rad);
    writer.Double(prefix + ".width_m", marking.width_m);
    writer.Double(prefix + ".length_m", marking.length_m);
    writer.UInt(prefix + ".style_id", marking.style_id.value);
  }
  return Result<std::string>::Ok(writer.Finish());
}

Result<LoadedRoad> LoadRoad(const std::string& text) {
  const auto repeated = [](std::string_view label) {
    return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                    std::string("road duplicate or zero ID: ") + std::string(label));
  };
  ArchiveReader reader{text};
  Result<bool> status = reader.Status();
  if (!status.ok) return Result<LoadedRoad>::Fail(status.failure_category, status.error);
  Result<std::uint64_t> next_id = reader.RequireU64("next_id");
  if (!next_id.ok) return Result<LoadedRoad>::Fail(next_id.failure_category, next_id.error);

  LoadedRoad loaded{};
  loaded.next_id = next_id.value;
  const auto require_count = [&reader](const std::string& key) { return count_value(reader, key); };

  Result<std::size_t> section_count = require_count("section_template.count");
  if (!section_count.ok) return Result<LoadedRoad>::Fail(section_count.failure_category, section_count.error);
  for (std::size_t i = 0; i < section_count.value; ++i) {
    const std::string prefix = "section_template." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    RoadLayoutTemplate section{};
    section.id = id.value;
    Result<std::size_t> strip_count = require_count(prefix + ".strip.count");
    if (!strip_count.ok) return Result<LoadedRoad>::Fail(strip_count.failure_category, strip_count.error);
    for (std::size_t j = 0; j < strip_count.value; ++j) {
      const std::string strip_prefix = prefix + ".strip." + std::to_string(j);
      Result<std::uint64_t> strip_id = reader.RequireU64(strip_prefix + ".id");
      Result<StripFunction> function =
          enum_value<StripFunction>(reader, strip_prefix + ".function", 0, 3);
      Result<double> width = reader.RequireDouble(strip_prefix + ".width_m");
      Result<double> slope = reader.RequireDouble(strip_prefix + ".cross_slope");
      Result<std::uint64_t> style = reader.RequireU64(strip_prefix + ".style_id");
      if (!strip_id.ok) return Result<LoadedRoad>::Fail(strip_id.failure_category, strip_id.error);
      if (!function.ok) return Result<LoadedRoad>::Fail(function.failure_category, function.error);
      if (!width.ok) return Result<LoadedRoad>::Fail(width.failure_category, width.error);
      if (!slope.ok) return Result<LoadedRoad>::Fail(slope.failure_category, slope.error);
      if (!style.ok) return Result<LoadedRoad>::Fail(style.failure_category, style.error);
      LaneSideMarkingPolicy side_marking{};
      for (const std::string_view side_key : {std::string_view{"left"}, std::string_view{"right"}}) {
        const std::string side_prefix =
            strip_prefix + ".side_marking." + std::string(side_key);
        Result<int> enabled = reader.RequireInt(side_prefix + ".enabled");
        Result<MarkingRole> side_role =
            enum_value<MarkingRole>(reader, side_prefix + ".role", 0, 5);
        Result<std::uint64_t> side_style = reader.RequireU64(side_prefix + ".style_id");
        Result<MarkingPlacement> side_placement =
            enum_value<MarkingPlacement>(reader, side_prefix + ".placement", 0, 3);
        if (!side_placement.ok) {
          return Result<LoadedRoad>::Fail(side_placement.failure_category,
                                          side_placement.error);
        }
        if (!enabled.ok) return Result<LoadedRoad>::Fail(enabled.failure_category, enabled.error);
        if (!side_role.ok) return Result<LoadedRoad>::Fail(side_role.failure_category, side_role.error);
        if (!side_style.ok) return Result<LoadedRoad>::Fail(side_style.failure_category, side_style.error);
        if (enabled.value != 0 && enabled.value != 1) {
          return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                          "lane side marking enabled flag is invalid");
        }
        const Result<LinePaint> side_paint =
            read_line_paint(reader, side_prefix, enabled.value == 1,
                            MarkingStyleId{side_style.value});
        if (!side_paint.ok)
          return Result<LoadedRoad>::Fail(side_paint.failure_category, side_paint.error);
        AutoMarkingPolicy policy{enabled.value == 1, side_role.value,
                                 MarkingStyleId{side_style.value},
                                 side_placement.value, side_paint.value};
        if (policy.enabled && !IsMarkingStyle(policy.style_id)) {
          return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                          "lane side marking style is unknown");
        }
        if (side_key == "left") {
          side_marking.left = policy;
        } else {
          side_marking.right = policy;
        }
      }
      section.strips.push_back(RoadLayoutStrip{strip_id.value, function.value, width.value, slope.value,
                                          SurfaceStyleId{style.value}, side_marking});
    }
    Result<std::size_t> lane_count = require_count(prefix + ".lane_band.count");
    if (!lane_count.ok) return Result<LoadedRoad>::Fail(lane_count.failure_category, lane_count.error);
    for (std::size_t j = 0; j < lane_count.value; ++j) {
      const std::string lane_prefix =
          prefix + ".lane_band." + std::to_string(j);
      Result<std::uint64_t> lane_id = reader.RequireU64(lane_prefix + ".id");
      Result<std::uint64_t> strip_id =
          reader.RequireU64(lane_prefix + ".surface_strip_id");
      Result<double> start =
          reader.RequireDouble(lane_prefix + ".lateral_start_m");
      Result<double> end =
          reader.RequireDouble(lane_prefix + ".lateral_end_m");
      Result<LaneTravelDirection> direction = enum_value<LaneTravelDirection>(
          reader, lane_prefix + ".direction", 0, 1);
      if (!lane_id.ok) return Result<LoadedRoad>::Fail(lane_id.failure_category, lane_id.error);
      if (!strip_id.ok) return Result<LoadedRoad>::Fail(strip_id.failure_category, strip_id.error);
      if (!start.ok) return Result<LoadedRoad>::Fail(start.failure_category, start.error);
      if (!end.ok) return Result<LoadedRoad>::Fail(end.failure_category, end.error);
      if (!direction.ok) return Result<LoadedRoad>::Fail(direction.failure_category, direction.error);
      section.lane_bands.push_back(
          LaneBand{lane_id.value, strip_id.value, start.value, end.value,
                   direction.value});
    }
    Result<std::size_t> boundary_count = require_count(prefix + ".boundary.count");
    if (!boundary_count.ok) return Result<LoadedRoad>::Fail(boundary_count.failure_category, boundary_count.error);
    for (std::size_t j = 0; j < boundary_count.value; ++j) {
      const std::string boundary_prefix = prefix + ".boundary." + std::to_string(j);
      Result<std::uint64_t> boundary_id = reader.RequireU64(boundary_prefix + ".boundary_id");
      Result<BoundaryRole> role = enum_value<BoundaryRole>(reader, boundary_prefix + ".role", 0, 3);
      Result<int> marking_enabled = reader.RequireInt(boundary_prefix + ".marking.enabled");
      Result<MarkingRole> marking_role =
          enum_value<MarkingRole>(reader, boundary_prefix + ".marking.role", 0, 5);
      Result<std::uint64_t> marking_style =
          reader.RequireU64(boundary_prefix + ".marking.style_id");
      Result<MarkingPlacement> marking_placement = enum_value<MarkingPlacement>(
          reader, boundary_prefix + ".marking.placement", 0, 3);
      if (!marking_placement.ok) {
        return Result<LoadedRoad>::Fail(marking_placement.failure_category,
                                        marking_placement.error);
      }
      if (!boundary_id.ok) return Result<LoadedRoad>::Fail(boundary_id.failure_category, boundary_id.error);
      if (!role.ok) return Result<LoadedRoad>::Fail(role.failure_category, role.error);
      if (!marking_enabled.ok) {
        return Result<LoadedRoad>::Fail(marking_enabled.failure_category, marking_enabled.error);
      }
      if (!marking_role.ok) return Result<LoadedRoad>::Fail(marking_role.failure_category, marking_role.error);
      if (!marking_style.ok) return Result<LoadedRoad>::Fail(marking_style.failure_category, marking_style.error);
      if (marking_enabled.value != 0 && marking_enabled.value != 1) {
        return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                        "boundary marking enabled flag is invalid");
      }
      BoundaryProfile boundary{};
      boundary.boundary_id = boundary_id.value;
      boundary.role = role.value;
      const Result<LinePaint> marking_paint =
          read_line_paint(reader, boundary_prefix + ".marking",
                          marking_enabled.value == 1,
                          MarkingStyleId{marking_style.value});
      if (!marking_paint.ok)
        return Result<LoadedRoad>::Fail(marking_paint.failure_category, marking_paint.error);
      boundary.marking = AutoMarkingPolicy{marking_enabled.value == 1, marking_role.value,
                                           MarkingStyleId{marking_style.value},
                                           marking_placement.value,
                                           marking_paint.value};
      Result<std::size_t> point_count = require_count(boundary_prefix + ".point.count");
      if (!point_count.ok) return Result<LoadedRoad>::Fail(point_count.failure_category, point_count.error);
      for (std::size_t k = 0; k < point_count.value; ++k) {
        const std::string point_prefix = boundary_prefix + ".point." + std::to_string(k);
        Result<double> lateral = reader.RequireDouble(point_prefix + ".lateral_m");
        Result<double> point_height = reader.RequireDouble(point_prefix + ".height_m");
        if (!lateral.ok) return Result<LoadedRoad>::Fail(lateral.failure_category, lateral.error);
        if (!point_height.ok) return Result<LoadedRoad>::Fail(point_height.failure_category, point_height.error);
        boundary.contour.push_back(ProfilePoint{lateral.value, point_height.value});
      }
      Result<std::size_t> style_count = require_count(boundary_prefix + ".segment_style.count");
      if (!style_count.ok) return Result<LoadedRoad>::Fail(style_count.failure_category, style_count.error);
      for (std::size_t k = 0; k < style_count.value; ++k) {
        Result<std::uint64_t> style =
            reader.RequireU64(boundary_prefix + ".segment_style." + std::to_string(k));
        if (!style.ok) return Result<LoadedRoad>::Fail(style.failure_category, style.error);
        if (!IsSurfaceStyle(SurfaceStyleId{style.value})) {
          return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                          "boundary profile surface style is unknown");
        }
        boundary.segment_styles.push_back(SurfaceStyleId{style.value});
      }
      section.boundaries.push_back(std::move(boundary));
    }
    Result<RoadClass> road_class = enum_value<RoadClass>(
        reader, prefix + ".road_class", static_cast<int>(RoadClass::kLocal),
        static_cast<int>(RoadClass::kMotorway));
    if (!road_class.ok) return Result<LoadedRoad>::Fail(road_class.failure_category, road_class.error);
    section.road_class = road_class.value;
    Result<double> offset =
        reader.RequireDouble(prefix + ".alignment_offset_from_left_m");
    if (!offset.ok) return Result<LoadedRoad>::Fail(offset.failure_category, offset.error);
    section.alignment_offset_from_left_m = offset.value;
    const Result<JunctionPaint> junction_paint =
        read_junction_paint(reader, prefix + ".junction_paint");
    if (!junction_paint.ok)
      return Result<LoadedRoad>::Fail(junction_paint.failure_category, junction_paint.error);
    section.junction_paint = junction_paint.value;
    if (!loaded.graph.layout_templates.insert(std::move(section)))
      return repeated("section_template");
  }

  Result<std::size_t> transition_count = require_count("transition.count");
  if (!transition_count.ok) return Result<LoadedRoad>::Fail(transition_count.failure_category, transition_count.error);
  for (std::size_t i = 0; i < transition_count.value; ++i) {
    const std::string prefix = "transition." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> from = reader.RequireU64(prefix + ".from_template");
    Result<std::uint64_t> to = reader.RequireU64(prefix + ".to_template");
    Result<DistanceRefKind> start_kind = enum_value<DistanceRefKind>(reader, prefix + ".start.kind", 0, 2);
    Result<double> start_value = reader.RequireDouble(prefix + ".start.value");
    Result<DistanceRefKind> end_kind = enum_value<DistanceRefKind>(reader, prefix + ".end.kind", 0, 2);
    Result<double> end_value = reader.RequireDouble(prefix + ".end.value");
    Result<TransitionAnchor> anchor = enum_value<TransitionAnchor>(reader, prefix + ".anchor", 0, 3);
    Result<std::uint64_t> anchor_boundary_id =
        reader.RequireU64(prefix + ".anchor_boundary_id");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!from.ok) return Result<LoadedRoad>::Fail(from.failure_category, from.error);
    if (!to.ok) return Result<LoadedRoad>::Fail(to.failure_category, to.error);
    if (!start_kind.ok) return Result<LoadedRoad>::Fail(start_kind.failure_category, start_kind.error);
    if (!start_value.ok) return Result<LoadedRoad>::Fail(start_value.failure_category, start_value.error);
    if (!end_kind.ok) return Result<LoadedRoad>::Fail(end_kind.failure_category, end_kind.error);
    if (!end_value.ok) return Result<LoadedRoad>::Fail(end_value.failure_category, end_value.error);
    if (!anchor.ok) return Result<LoadedRoad>::Fail(anchor.failure_category, anchor.error);
    if (!anchor_boundary_id.ok) {
      return Result<LoadedRoad>::Fail(anchor_boundary_id.failure_category,
                                      anchor_boundary_id.error);
    }
    RoadLayoutTransition transition{id.value, from.value, to.value,
                                 DistanceRef{start_kind.value, start_value.value},
                                 DistanceRef{end_kind.value, end_value.value},
                                 anchor.value, anchor_boundary_id.value, {}};
    Result<std::size_t> rule_count = require_count(prefix + ".rule.count");
    if (!rule_count.ok) return Result<LoadedRoad>::Fail(rule_count.failure_category, rule_count.error);
    for (std::size_t j = 0; j < rule_count.value; ++j) {
      const std::string rule_prefix = prefix + ".rule." + std::to_string(j);
      Result<std::uint64_t> strip_id = reader.RequireU64(rule_prefix + ".strip_id");
      Result<TransitionAction> action = enum_value<TransitionAction>(reader, rule_prefix + ".action", 0, 5);
      if (!strip_id.ok) return Result<LoadedRoad>::Fail(strip_id.failure_category, strip_id.error);
      if (!action.ok) return Result<LoadedRoad>::Fail(action.failure_category, action.error);
      transition.rules.push_back(RoadLayoutTransitionRule{strip_id.value, action.value});
    }
    if (!loaded.graph.transitions.insert(std::move(transition)))
      return repeated("transition");
  }

  Result<std::size_t> node_count = require_count("node.count");
  if (!node_count.ok) return Result<LoadedRoad>::Fail(node_count.failure_category, node_count.error);
  for (std::size_t i = 0; i < node_count.value; ++i) {
    const std::string prefix = "node." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<Vec2d> position = vec2(reader, prefix + ".position");
    Result<double> elevation = reader.RequireDouble(prefix + ".elevation_m");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!position.ok) return Result<LoadedRoad>::Fail(position.failure_category, position.error);
    if (!elevation.ok) {
      return Result<LoadedRoad>::Fail(elevation.failure_category,
                                      elevation.error);
    }
    Result<std::uint64_t> follows =
        reader.RequireU64(prefix + ".follows_ground");
    if (!follows.ok || follows.value > 1) {
      return Result<LoadedRoad>::Fail(
          CommitFailureCategory::kInvalidInput,
          follows.ok ? "road node ground flag is invalid" : follows.error);
    }
    if (!loaded.graph.nodes.insert(RoadNode{id.value, position.value,
                                          elevation.value,
                                          follows.value == 1}))
      return repeated("node");
  }

  Result<std::size_t> policy_count = require_count("connection_policy_override.count");
  if (!policy_count.ok) return Result<LoadedRoad>::Fail(policy_count.failure_category, policy_count.error);
  for (std::size_t i = 0; i < policy_count.value; ++i) {
    const std::string prefix = "connection_policy_override." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> node_id = reader.RequireU64(prefix + ".node_id");
    Result<NodeConnectionPolicy> policy = enum_value<NodeConnectionPolicy>(reader, prefix + ".policy", 0, 4);
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!node_id.ok) return Result<LoadedRoad>::Fail(node_id.failure_category, node_id.error);
    if (!policy.ok) return Result<LoadedRoad>::Fail(policy.failure_category, policy.error);
    if (!loaded.graph.connection_policy_overrides.insert(
        NodeConnectionPolicyOverride{id.value, node_id.value, policy.value}))
      return repeated("connection_policy");
  }

  Result<std::size_t> approach_override_count = require_count("approach_geometry_override.count");
  if (!approach_override_count.ok) {
    return Result<LoadedRoad>::Fail(approach_override_count.failure_category, approach_override_count.error);
  }
  for (std::size_t i = 0; i < approach_override_count.value; ++i) {
    const std::string prefix = "approach_geometry_override." + std::to_string(i);
    Result<ApproachKey> key = read_approach_key(reader, prefix);
    Result<int> setback_mode = reader.RequireInt(prefix + ".setback.mode");
    Result<int> lateral_mode = reader.RequireInt(prefix + ".lateral_shift.mode");
    if (!key.ok) return Result<LoadedRoad>::Fail(key.failure_category, key.error);
    if (!setback_mode.ok) return Result<LoadedRoad>::Fail(setback_mode.failure_category, setback_mode.error);
    if (!lateral_mode.ok) return Result<LoadedRoad>::Fail(lateral_mode.failure_category, lateral_mode.error);
    if ((setback_mode.value != 0 && setback_mode.value != 1) ||
        (lateral_mode.value != 0 && lateral_mode.value != 1)) {
      return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                      "approach geometry override mode is invalid");
    }
    ApproachGeometryOverride override{};
    override.key = key.value;
    if (setback_mode.value == 1) {
      Result<double> value = reader.RequireDouble(prefix + ".setback.value");
      if (!value.ok) return Result<LoadedRoad>::Fail(value.failure_category, value.error);
      override.setback_m = ManualDoubleOverride{true, value.value};
    }
    if (lateral_mode.value == 1) {
      Result<double> value = reader.RequireDouble(prefix + ".lateral_shift.value");
      if (!value.ok) return Result<LoadedRoad>::Fail(value.failure_category, value.error);
      override.lateral_shift_m = ManualDoubleOverride{true, value.value};
    }
    if (reader.Has(prefix + ".left_corner")) {
      Result<CornerCut> value = enum_value<CornerCut>(reader, prefix + ".left_corner", 1, 2);
      if (!value.ok) return Result<LoadedRoad>::Fail(value.failure_category, value.error);
      override.left_corner = value.value;
    }
    if (reader.Has(prefix + ".passes")) {
      Result<int> value = reader.RequireInt(prefix + ".passes");
      if (!value.ok) return Result<LoadedRoad>::Fail(value.failure_category, value.error);
      if (value.value != 1) {
        return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                        "approach passing flag is invalid");
      }
      override.passes = true;
    }
    if (!loaded.graph.approach_geometry_overrides.insert(override))
      return repeated("approach_geometry_override");
  }

  Result<std::size_t> auto_marking_override_count =
      require_count("auto_marking_override.count");
  if (!auto_marking_override_count.ok) {
    return Result<LoadedRoad>::Fail(auto_marking_override_count.failure_category,
                                    auto_marking_override_count.error);
  }
  for (std::size_t i = 0; i < auto_marking_override_count.value; ++i) {
    const std::string prefix = "auto_marking_override." + std::to_string(i);
    Result<AutoMarkingKey> key = read_auto_marking_key(reader, prefix + ".key");
    Result<int> suppressed = reader.RequireInt(prefix + ".suppressed");
    if (!key.ok) return Result<LoadedRoad>::Fail(key.failure_category, key.error);
    if (!suppressed.ok) return Result<LoadedRoad>::Fail(suppressed.failure_category, suppressed.error);
    if (suppressed.value != 0 && suppressed.value != 1) {
      return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                      "auto marking override suppressed flag is invalid");
    }
    if (!loaded.graph.auto_marking_overrides.insert(
        AutoMarkingOverride{key.value, suppressed.value == 1}))
      return repeated("auto_marking_override");
  }

  Result<std::size_t> junction_marking_override_count =
      require_count("junction_marking_override.count");
  if (!junction_marking_override_count.ok) {
    return Result<LoadedRoad>::Fail(junction_marking_override_count.failure_category,
                                    junction_marking_override_count.error);
  }
  for (std::size_t i = 0; i < junction_marking_override_count.value; ++i) {
    const std::string prefix = "junction_marking_override." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> node_id = reader.RequireU64(prefix + ".node_id");
    Result<ApproachKey> source_approach =
        read_approach_key(reader, prefix + ".source.approach");
    Result<std::uint64_t> source_boundary =
        reader.RequireU64(prefix + ".source.boundary_id");
    Result<MarkingRole> source_role =
        enum_value<MarkingRole>(reader, prefix + ".source.role", 0, 5);
    Result<JunctionMarkingAction> action =
        enum_value<JunctionMarkingAction>(reader, prefix + ".action", 0, 2);
    Result<int> target_has = reader.RequireInt(prefix + ".target.has_value");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!node_id.ok) return Result<LoadedRoad>::Fail(node_id.failure_category, node_id.error);
    if (!source_approach.ok) return Result<LoadedRoad>::Fail(source_approach.failure_category, source_approach.error);
    if (!source_boundary.ok) return Result<LoadedRoad>::Fail(source_boundary.failure_category, source_boundary.error);
    if (!source_role.ok) return Result<LoadedRoad>::Fail(source_role.failure_category, source_role.error);
    if (!action.ok) return Result<LoadedRoad>::Fail(action.failure_category, action.error);
    if (!target_has.ok) return Result<LoadedRoad>::Fail(target_has.failure_category, target_has.error);
    if (target_has.value != 0 && target_has.value != 1) {
      return Result<LoadedRoad>::Fail(CommitFailureCategory::kInvalidInput,
                                      "junction marking override target flag is invalid");
    }
    JunctionMarkingOverride override{};
    override.id = id.value;
    override.node_id = node_id.value;
    override.source = JunctionMarkingEndpoint{source_approach.value,
                                              source_boundary.value,
                                              source_role.value};
    override.action = action.value;
    if (target_has.value == 1) {
      Result<ApproachKey> target_approach =
          read_approach_key(reader, prefix + ".target.approach");
      Result<std::uint64_t> target_boundary =
          reader.RequireU64(prefix + ".target.boundary_id");
      Result<MarkingRole> target_role =
          enum_value<MarkingRole>(reader, prefix + ".target.role", 0, 5);
      if (!target_approach.ok) return Result<LoadedRoad>::Fail(target_approach.failure_category, target_approach.error);
      if (!target_boundary.ok) return Result<LoadedRoad>::Fail(target_boundary.failure_category, target_boundary.error);
      if (!target_role.ok) return Result<LoadedRoad>::Fail(target_role.failure_category, target_role.error);
      override.target = JunctionMarkingEndpoint{target_approach.value,
                                                target_boundary.value,
                                                target_role.value};
    }
    if (!loaded.graph.junction_marking_overrides.insert(override))
      return repeated("junction_marking_override");
  }

  // Every road saved before structures lies on the ground.
  const bool has_structures = reader.Has("structure.count");
  Result<std::size_t> structure_count =
      has_structures ? require_count("structure.count") : Result<std::size_t>::Ok(0);
  if (!structure_count.ok)
    return Result<LoadedRoad>::Fail(structure_count.failure_category, structure_count.error);
  for (std::size_t i = 0; i < structure_count.value; ++i) {
    const std::string prefix = "structure." + std::to_string(i);
    const Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    const Result<StructureKind> kind = enum_value<StructureKind>(reader, prefix + ".kind", 0, 2);
    const Result<std::uint64_t> style = reader.RequireU64(prefix + ".style_id");
    const Result<double> headroom = reader.RequireDouble(prefix + ".headroom_below_m");
    const Result<double> spacing = reader.RequireDouble(prefix + ".pier.spacing_m");
    const Result<double> column = reader.RequireDouble(prefix + ".pier.column_width_m");
    const Result<double> clear = reader.RequireDouble(prefix + ".pier.clear_m");
    const Result<double> reach = reader.RequireDouble(prefix + ".pier.reach_m");
    for (const Result<double>& read : {headroom, spacing, column, clear, reach}) {
      if (!read.ok) return Result<LoadedRoad>::Fail(read.failure_category, read.error);
    }
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!kind.ok) return Result<LoadedRoad>::Fail(kind.failure_category, kind.error);
    if (!style.ok) return Result<LoadedRoad>::Fail(style.failure_category, style.error);
    RoadStructure structure{id.value, kind.value, {}, SurfaceStyleId{style.value}, headroom.value,
                            PierRule{spacing.value, column.value, clear.value, reach.value}};
    const Result<std::size_t> point_count = require_count(prefix + ".point.count");
    if (!point_count.ok) return Result<LoadedRoad>::Fail(point_count.failure_category, point_count.error);
    for (std::size_t j = 0; j < point_count.value; ++j) {
      const std::string point_prefix = prefix + ".point." + std::to_string(j);
      const Result<double> lateral = reader.RequireDouble(point_prefix + ".lateral_m");
      const Result<double> height = reader.RequireDouble(point_prefix + ".height_m");
      if (!lateral.ok) return Result<LoadedRoad>::Fail(lateral.failure_category, lateral.error);
      if (!height.ok) return Result<LoadedRoad>::Fail(height.failure_category, height.error);
      structure.contour.push_back({lateral.value, height.value});
    }
    if (!loaded.graph.structures.insert(std::move(structure))) return repeated("structure");
  }

  Result<std::size_t> segment_count = require_count("segment.count");
  if (!segment_count.ok) return Result<LoadedRoad>::Fail(segment_count.failure_category, segment_count.error);
  for (std::size_t i = 0; i < segment_count.value; ++i) {
    const std::string prefix = "segment." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> node_a = reader.RequireU64(prefix + ".node_a");
    Result<std::uint64_t> node_b = reader.RequireU64(prefix + ".node_b");
    Result<std::uint64_t> layout_template = reader.RequireU64(prefix + ".section_template");
    Result<std::uint64_t> transition = reader.RequireU64(prefix + ".transition");
    Result<SegmentShapeIntent> intent =
        enum_value<SegmentShapeIntent>(reader, prefix + ".shape.intent", 0, 1);
    Result<Vec2d> start_handle = vec2(reader, prefix + ".shape.start_handle");
    Result<Vec2d> end_handle = vec2(reader, prefix + ".shape.end_handle");
    Result<double> corner_radius = reader.RequireDouble(prefix + ".corner_radius_m");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!node_a.ok) return Result<LoadedRoad>::Fail(node_a.failure_category, node_a.error);
    if (!node_b.ok) return Result<LoadedRoad>::Fail(node_b.failure_category, node_b.error);
    if (!layout_template.ok) return Result<LoadedRoad>::Fail(layout_template.failure_category, layout_template.error);
    if (!transition.ok) return Result<LoadedRoad>::Fail(transition.failure_category, transition.error);
    if (!intent.ok) return Result<LoadedRoad>::Fail(intent.failure_category, intent.error);
    if (!start_handle.ok) return Result<LoadedRoad>::Fail(start_handle.failure_category, start_handle.error);
    if (!end_handle.ok) return Result<LoadedRoad>::Fail(end_handle.failure_category, end_handle.error);
    if (!corner_radius.ok) {
      return Result<LoadedRoad>::Fail(corner_radius.failure_category,
                                      corner_radius.error);
    }
    RoadSegment segment{id.value, node_a.value, node_b.value,
                        SegmentShape{start_handle.value, {}, end_handle.value,
                                     intent.value},
                        layout_template.value,
                        transition.value == 0 ? std::nullopt
                                              : std::optional<RoadLayoutTransitionId>(transition.value),
                        corner_radius.value};
    if (has_structures) {
      const Result<std::uint64_t> structure = reader.RequireU64(prefix + ".structure");
      if (!structure.ok) return Result<LoadedRoad>::Fail(structure.failure_category, structure.error);
      segment.structure = structure.value;
    }
    for (const auto& [key, field] : {std::pair{".laid_years", &segment.condition.laid_years},
                                     std::pair{".dirt", &segment.condition.dirt}}) {
      if (!reader.Has(prefix + key)) continue;
      const Result<double> value = reader.RequireDouble(prefix + key);
      if (!value.ok) return Result<LoadedRoad>::Fail(value.failure_category, value.error);
      *field = value.value;
    }
    Result<std::size_t> knot_count = require_count(prefix + ".shape.knot.count");
    if (!knot_count.ok) return Result<LoadedRoad>::Fail(knot_count.failure_category, knot_count.error);
    for (std::size_t j = 0; j < knot_count.value; ++j) {
      const std::string knot_prefix = prefix + ".shape.knot." + std::to_string(j);
      Result<Vec2d> position = vec2(reader, knot_prefix + ".position");
      Result<Vec2d> handle_in = vec2(reader, knot_prefix + ".handle_in");
      Result<Vec2d> handle_out = vec2(reader, knot_prefix + ".handle_out");
      if (!position.ok) return Result<LoadedRoad>::Fail(position.failure_category, position.error);
      if (!handle_in.ok) return Result<LoadedRoad>::Fail(handle_in.failure_category, handle_in.error);
      if (!handle_out.ok) return Result<LoadedRoad>::Fail(handle_out.failure_category, handle_out.error);
      segment.shape.internal_knots.push_back(
          SegmentKnot{position.value, handle_in.value, handle_out.value});
    }
    Result<std::size_t> break_count =
        require_count(prefix + ".grade_break.count");
    if (!break_count.ok) {
      return Result<LoadedRoad>::Fail(break_count.failure_category,
                                      break_count.error);
    }
    for (std::size_t j = 0; j < break_count.value; ++j) {
      const std::string break_prefix =
          prefix + ".grade_break." + std::to_string(j);
      Result<double> along = reader.RequireDouble(break_prefix + ".along");
      Result<double> elevation =
          reader.RequireDouble(break_prefix + ".elevation_m");
      if (!along.ok)
        return Result<LoadedRoad>::Fail(along.failure_category, along.error);
      if (!elevation.ok) {
        return Result<LoadedRoad>::Fail(elevation.failure_category,
                                        elevation.error);
      }
      segment.grade_breaks.push_back({along.value, elevation.value});
    }
    if (!loaded.graph.segments.insert(std::move(segment)))
      return repeated("segment");
  }

  Result<std::size_t> lane_connection_count = require_count("lane_connection.count");
  if (!lane_connection_count.ok) {
    return Result<LoadedRoad>::Fail(lane_connection_count.failure_category,
                                    lane_connection_count.error);
  }
  for (std::size_t i = 0; i < lane_connection_count.value; ++i) {
    const std::string prefix = "lane_connection." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<LaneEndpointKey> source = read_lane_endpoint_key(reader, prefix + ".source");
    Result<LaneEndpointKey> target = read_lane_endpoint_key(reader, prefix + ".target");
    Result<LaneConnectionKind> kind =
        enum_value<LaneConnectionKind>(reader, prefix + ".kind", 0, 4);
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!source.ok) return Result<LoadedRoad>::Fail(source.failure_category, source.error);
    if (!target.ok) return Result<LoadedRoad>::Fail(target.failure_category, target.error);
    if (!kind.ok) return Result<LoadedRoad>::Fail(kind.failure_category, kind.error);
    if (!loaded.graph.lane_connections.insert(
        LaneConnection{id.value, source.value, target.value, kind.value}))
      return repeated("lane_connection");
  }

  Result<std::size_t> boundary_continuation_count =
      require_count("boundary_continuation.count");
  if (!boundary_continuation_count.ok) {
    return Result<LoadedRoad>::Fail(boundary_continuation_count.failure_category,
                                    boundary_continuation_count.error);
  }
  for (std::size_t i = 0; i < boundary_continuation_count.value; ++i) {
    const std::string prefix = "boundary_continuation." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<BoundaryEndpointKey> source =
        read_boundary_endpoint_key(reader, prefix + ".source");
    Result<BoundaryEndpointKey> target =
        read_boundary_endpoint_key(reader, prefix + ".target");
    Result<int> kind = reader.RequireInt(prefix + ".kind");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!source.ok) return Result<LoadedRoad>::Fail(source.failure_category, source.error);
    if (!target.ok) return Result<LoadedRoad>::Fail(target.failure_category, target.error);
    if (!kind.ok) return Result<LoadedRoad>::Fail(kind.failure_category, kind.error);
    if (!loaded.graph.boundary_continuations.insert(
        BoundaryContinuation{id.value, source.value, target.value,
                             static_cast<BoundaryContinuationKind>(kind.value)}))
      return repeated("boundary_continuation");
  }

  Result<std::size_t> corridor_count = require_count("corridor.count");
  if (!corridor_count.ok) {
    return Result<LoadedRoad>::Fail(corridor_count.failure_category,
                                    corridor_count.error);
  }
  for (std::size_t i = 0; i < corridor_count.value; ++i) {
    const std::string prefix = "corridor." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> layout_template =
        reader.RequireU64(prefix + ".section_template_id");
    Result<std::size_t> ref_count =
        require_count(prefix + ".segment.count");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!layout_template.ok) {
      return Result<LoadedRoad>::Fail(layout_template.failure_category,
                                      layout_template.error);
    }
    if (!ref_count.ok) {
      return Result<LoadedRoad>::Fail(ref_count.failure_category, ref_count.error);
    }
    RoadCorridor corridor{id.value, layout_template.value, {}};
    for (std::size_t j = 0; j < ref_count.value; ++j) {
      const std::string ref_prefix =
          prefix + ".segment." + std::to_string(j);
      Result<std::uint64_t> segment =
          reader.RequireU64(ref_prefix + ".segment_id");
      Result<int> reversed = reader.RequireInt(ref_prefix + ".reversed");
      if (!segment.ok) {
        return Result<LoadedRoad>::Fail(segment.failure_category, segment.error);
      }
      if (!reversed.ok || (reversed.value != 0 && reversed.value != 1)) {
        return Result<LoadedRoad>::Fail(
            CommitFailureCategory::kInvalidInput,
            "road corridor reversed flag is invalid");
      }
      corridor.segments.push_back(
          DirectedSegmentRef{segment.value, reversed.value == 1});
    }
    if (!loaded.graph.corridors.insert(std::move(corridor)))
      return repeated("corridor");
  }

  Result<std::size_t> manual_line_count = require_count("manual_line.count");
  if (!manual_line_count.ok) return Result<LoadedRoad>::Fail(manual_line_count.failure_category, manual_line_count.error);
  for (std::size_t i = 0; i < manual_line_count.value; ++i) {
    const std::string prefix = "manual_line." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> owner = reader.RequireU64(prefix + ".owner_segment_id");
    Result<std::uint64_t> style = reader.RequireU64(prefix + ".style_id");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!owner.ok) return Result<LoadedRoad>::Fail(owner.failure_category, owner.error);
    if (!style.ok) return Result<LoadedRoad>::Fail(style.failure_category, style.error);
    const Result<LinePaint> paint =
        read_line_paint(reader, prefix, true, MarkingStyleId{style.value});
    if (!paint.ok) return Result<LoadedRoad>::Fail(paint.failure_category, paint.error);
    ManualLineMarking marking{id.value, owner.value, {}, MarkingStyleId{style.value},
                              paint.value};
    Result<std::size_t> span_count = require_count(prefix + ".path.span.count");
    if (!span_count.ok) return Result<LoadedRoad>::Fail(span_count.failure_category, span_count.error);
    for (std::size_t j = 0; j < span_count.value; ++j) {
      Result<BezierSpan> span = read_span(reader, prefix + ".path.span." + std::to_string(j));
      if (!span.ok) return Result<LoadedRoad>::Fail(span.failure_category, span.error);
      marking.path.spans.push_back(span.value);
    }
    if (!loaded.graph.manual_lines.insert(std::move(marking)))
      return repeated("manual_line");
  }

  // Roads saved before an edge could be lowered have no such table.
  Result<std::size_t> side_override_count =
      reader.Has("side_override.count") ? require_count("side_override.count") : Result<std::size_t>::Ok(0);
  if (!side_override_count.ok)
    return Result<LoadedRoad>::Fail(side_override_count.failure_category, side_override_count.error);
  for (std::size_t i = 0; i < side_override_count.value; ++i) {
    const std::string prefix = "side_override." + std::to_string(i);
    const Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    const Result<std::uint64_t> segment = reader.RequireU64(prefix + ".segment_id");
    const Result<RoadSide> side = enum_value<RoadSide>(reader, prefix + ".side", 0, 1);
    const Result<DistanceRefKind> kind = enum_value<DistanceRefKind>(reader, prefix + ".middle.kind", 0, 1);
    const Result<double> middle = reader.RequireDouble(prefix + ".middle.value");
    const Result<double> length = reader.RequireDouble(prefix + ".length_m");
    const Result<double> step = reader.RequireDouble(prefix + ".edge_step_m");
    const Result<double> ramp = reader.RequireDouble(prefix + ".ramp_m");
    const Result<std::uint64_t> generated = reader.Has(prefix + ".generated")
                                                ? reader.RequireU64(prefix + ".generated")
                                                : Result<std::uint64_t>::Ok(0);
    if (!generated.ok) return Result<LoadedRoad>::Fail(generated.failure_category, generated.error);
    for (const Result<double>& read : {middle, length, step, ramp}) {
      if (!read.ok) return Result<LoadedRoad>::Fail(read.failure_category, read.error);
    }
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!segment.ok) return Result<LoadedRoad>::Fail(segment.failure_category, segment.error);
    if (!side.ok) return Result<LoadedRoad>::Fail(side.failure_category, side.error);
    if (!kind.ok) return Result<LoadedRoad>::Fail(kind.failure_category, kind.error);
    if (!loaded.graph.side_overrides.insert(SideOverride{id.value, segment.value, side.value,
                                                         {kind.value, middle.value}, length.value,
                                                         step.value, ramp.value,
                                                         generated.value != 0}))
      return repeated("side_override");
  }

  // Roads saved before there were areas have no such table.
  const Result<std::size_t> area_count =
      reader.Has("area.count") ? require_count("area.count") : Result<std::size_t>::Ok(0);
  if (!area_count.ok) return Result<LoadedRoad>::Fail(area_count.failure_category, area_count.error);
  for (std::size_t i = 0; i < area_count.value; ++i) {
    const std::string prefix = "area." + std::to_string(i);
    const Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    const Result<double> elevation = reader.RequireDouble(prefix + ".elevation_m");
    Result<AreaRing> outline = read_area_ring(reader, prefix + ".outline");
    const Result<std::size_t> island_count = require_count(prefix + ".island.count");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!elevation.ok) return Result<LoadedRoad>::Fail(elevation.failure_category, elevation.error);
    if (!outline.ok) return Result<LoadedRoad>::Fail(outline.failure_category, outline.error);
    if (!island_count.ok) return Result<LoadedRoad>::Fail(island_count.failure_category, island_count.error);
    RoadArea area{id.value, std::move(outline.value), {}, elevation.value};
    for (std::size_t j = 0; j < island_count.value; ++j) {
      Result<AreaRing> island = read_area_ring(reader, prefix + ".island." + std::to_string(j));
      if (!island.ok) return Result<LoadedRoad>::Fail(island.failure_category, island.error);
      area.islands.push_back(std::move(island.value));
    }
    if (!loaded.graph.areas.insert(std::move(area))) return repeated("area");
  }

  Result<std::size_t> manual_area_count = require_count("manual_area.count");
  if (!manual_area_count.ok) return Result<LoadedRoad>::Fail(manual_area_count.failure_category, manual_area_count.error);
  for (std::size_t i = 0; i < manual_area_count.value; ++i) {
    const std::string prefix = "manual_area." + std::to_string(i);
    Result<std::uint64_t> id = reader.RequireU64(prefix + ".id");
    Result<std::uint64_t> owner = reader.RequireU64(prefix + ".owner_segment_id");
    Result<Vec2d> frame_origin = vec2(reader, prefix + ".frame_origin");
    Result<double> rotation = reader.RequireDouble(prefix + ".rotation_rad");
    Result<double> width = reader.RequireDouble(prefix + ".width_m");
    Result<double> length = reader.RequireDouble(prefix + ".length_m");
    Result<std::uint64_t> style = reader.RequireU64(prefix + ".style_id");
    if (!id.ok) return Result<LoadedRoad>::Fail(id.failure_category, id.error);
    if (!owner.ok) return Result<LoadedRoad>::Fail(owner.failure_category, owner.error);
    if (!frame_origin.ok) return Result<LoadedRoad>::Fail(frame_origin.failure_category, frame_origin.error);
    if (!rotation.ok) return Result<LoadedRoad>::Fail(rotation.failure_category, rotation.error);
    if (!width.ok) return Result<LoadedRoad>::Fail(width.failure_category, width.error);
    if (!length.ok) return Result<LoadedRoad>::Fail(length.failure_category, length.error);
    if (!style.ok) return Result<LoadedRoad>::Fail(style.failure_category, style.error);
    if (!loaded.graph.manual_areas.insert(ManualAreaMarking{
        id.value, owner.value, frame_origin.value, rotation.value, width.value, length.value,
        MarkingStyleId{style.value}}))
      return repeated("manual_area");
  }

  Result<bool> finish = reader.Finish();
  if (!finish.ok) return Result<LoadedRoad>::Fail(finish.failure_category, finish.error);
  Result<bool> valid = ValidateAuthoritativeGraph(loaded.graph, loaded.next_id);
  if (!valid.ok) return Result<LoadedRoad>::Fail(valid.failure_category, valid.error);
  return Result<LoadedRoad>::Ok(std::move(loaded));
}

} // namespace city::road::persistence
