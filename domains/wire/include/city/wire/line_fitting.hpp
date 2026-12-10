#pragma once

#include "city/wire/coord_utils.hpp"
#include "city/wire/workflow_types.hpp"

namespace city::wire {

// A single rigid asset in its authored local frame. The line passes through
// its origin along X. The optional wire socket is where a branch leaves it.
struct LineFitting {
  const ModelAssemblyPart* part = nullptr;
  const ModelAssemblySocket* outlet = nullptr;
  double before_m = 0.0;
  double after_m = 0.0;
};

inline LineFitting line_fitting(const ModelAssemblyTemplate& assembly) {
  if (assembly.parts.size() != 1) return {};
  const auto& part = assembly.parts.front();
  const auto& local = part.local_transform;
  if (part.fit_mode != ModelFitMode::kRigid || Length(local.position) > kGeometryToleranceM ||
      Length(local.rotation_euler_deg) > kAngleToleranceDeg ||
      Length(local.scale - Vec3d{1, 1, 1}) > kLooseUnitlessTolerance) return {};
  LineFitting fit{&part};
  for (const auto& socket : part.sockets) {
    const auto& p = socket.local_position;
    if (assembly.wire_socket && assembly.wire_socket->part_id == part.part_id &&
        assembly.wire_socket->socket_name == socket.name) fit.outlet = &socket;
    if (std::hypot(p.y, p.z) > kGeometryToleranceM) continue;
    if (socket.name == "line_in") fit.before_m = -p.x;
    if (socket.name == "line_out") fit.after_m = p.x;
  }
  if (fit.before_m <= 0 || fit.after_m <= 0 || (assembly.wire_socket && !fit.outlet)) return {};
  return fit;
}

template<class Assemblies>
inline const char* lead_fitting_error(const BundleTemplate& bundle, const Assemblies& assemblies) {
  for (auto id : {bundle.tap_assembly_id, bundle.outlet_binding_assembly_id}) {
    if (id == kInvalidModelAssemblyTemplateId) continue;
    const auto it = assemblies.find(id);
    if (it == assemblies.end()) return "Lead fitting references an unknown assembly";
    const auto fit = line_fitting(it->second);
    if (!fit.part) return "Lead fitting requires a rigid asset with line_in and line_out on its X axis";
    if (id == bundle.tap_assembly_id && !fit.outlet) return "Tap fitting requires a branch wire socket";
  }
  return nullptr;
}

} // namespace city::wire
