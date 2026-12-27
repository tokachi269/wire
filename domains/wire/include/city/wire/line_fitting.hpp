#pragma once

#include "city/wire/coord_utils.hpp"
#include "city/wire/workflow_types.hpp"

#include <charconv>
#include <optional>
#include <string_view>

namespace city::wire {

struct ConnectionSocket {
  ConnectionCategory category;
  std::size_t index;
};

inline std::optional<ConnectionSocket> connection_socket(std::string_view name) {
  if (!name.starts_with("connect_")) return std::nullopt;
  name.remove_prefix(8);
  const auto split = name.find('_');
  if (split == name.npos) return std::nullopt;
  const auto kind = name.substr(0, split);
  name.remove_prefix(split + 1);
  std::size_t index{};
  const auto end = name.data() + name.size();
  const auto result = std::from_chars(name.data(), end, index);
  if (result.ec != std::errc{} || result.ptr != end) return std::nullopt;
  if (kind == "hv") return ConnectionSocket{ConnectionCategory::kHighVoltage, index};
  if (kind == "lv") return ConnectionSocket{ConnectionCategory::kLowVoltage, index};
  if (kind == "comm") return ConnectionSocket{ConnectionCategory::kCommunication, index};
  if (kind == "optical") return ConnectionSocket{ConnectionCategory::kOptical, index};
  return std::nullopt;
}

// A single rigid asset in its authored local frame. The line passes through
// its origin along X. The optional wire socket is where a branch leaves it.
struct LineFitting {
  const ModelAssemblyPart* part = nullptr;
  const ModelAssemblySocket* outlet = nullptr;
  const ModelAssemblySocket* route_start = nullptr;
  const ModelAssemblySocket* start_handle = nullptr;
  const ModelAssemblySocket* end_handle = nullptr;
  const ModelAssemblySocket* route_end = nullptr;
  const ModelAssemblySocket* entry = nullptr;
  const ModelAssemblySocket* exit = nullptr;
  double before_m() const { return -entry->local_position.x; }
  double after_m() const { return exit->local_position.x; }
};

// The parts of a fitting are alternatives: one of them is put up at each place.
inline LineFitting line_fitting(const ModelAssemblyTemplate& assembly, std::size_t choice = 0) {
  if (choice >= assembly.parts.size()) return {};
  const auto& part = assembly.parts[choice];
  const auto& local = part.local_transform;
  if (part.fit_mode != ModelFitMode::kRigid || Length(local.position) > kGeometryToleranceM ||
      Length(local.rotation_euler_deg) > kAngleToleranceDeg ||
      Length(local.scale - Vec3d{1, 1, 1}) > kLooseUnitlessTolerance) return {};
  LineFitting fit{&part};
  for (const auto& socket : part.sockets) {
    if (socket.name == "route_start") fit.route_start = &socket;
    if (socket.name == "route_start_handle") fit.start_handle = &socket;
    if (socket.name == "route_end_handle") fit.end_handle = &socket;
    if (socket.name == "route_end") fit.route_end = &socket;
    const auto& p = socket.local_position;
    if (assembly.wire_socket && assembly.wire_socket->part_id == part.part_id &&
        assembly.wire_socket->socket_name == socket.name) fit.outlet = &socket;
    if (std::hypot(p.y, p.z) > kGeometryToleranceM) continue;
    if (socket.name == "line_in" && p.x < 0.0) fit.entry = &socket;
    if (socket.name == "line_out" && p.x > 0.0) fit.exit = &socket;
  }
  if (!fit.entry || !fit.exit || (assembly.wire_socket && !fit.outlet)) return {};
  return fit;
}

template<class Assemblies>
inline const char* lead_fitting_error(const BundleTemplate& bundle, const Assemblies& assemblies) {
  for (double distance : {bundle.tap_inset_m, bundle.inline_min_span_m, bundle.inline_distance_m,
                          bundle.inline_clearance_m}) {
    if (!std::isfinite(distance) || distance < 0.0) return "Fitting distances must be finite and non-negative";
  }
  if (!std::isfinite(bundle.inline_fraction) || bundle.inline_fraction < 0.0 ||
      bundle.inline_fraction > 1.0) {
    return "Inline fitting fraction must be finite and lie within the span";
  }
  for (auto id : {bundle.inline_assembly_id, bundle.tap_assembly_id, bundle.outlet_binding_assembly_id, bundle.support_branch_assembly_id}) {
    if (id == kInvalidModelAssemblyTemplateId) continue;
    const auto it = assemblies.find(id);
    if (it == assemblies.end()) return "Lead fitting references an unknown assembly";
    if (it->second.parts.size() > 1 && id != bundle.inline_assembly_id)
      return "Only a fitting set into the span may offer alternatives";
    for (std::size_t choice = 1; choice < it->second.parts.size(); ++choice) {
      if (!line_fitting(it->second, choice).part)
        return "Lead fitting requires a rigid asset with line_in and line_out on its X axis";
    }
    const auto fit = line_fitting(it->second);
    if (!fit.part) return "Lead fitting requires a rigid asset with line_in and line_out on its X axis";
    if ((fit.route_start || fit.start_handle || fit.end_handle || fit.route_end) &&
        !(fit.route_start && fit.start_handle && fit.end_handle && fit.route_end &&
          fit.route_end->local_position.z > kLengthToleranceM))
      return "Branch cable bend requires both endpoints, both handles and a positive outgoing reach";
    if ((id == bundle.tap_assembly_id || id == bundle.support_branch_assembly_id) && !fit.outlet)
      return "Branch fitting requires a wire socket";
  }
  return nullptr;
}

} // namespace city::wire
