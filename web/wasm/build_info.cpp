#include <emscripten/bind.h>

#include <string>

// Apart from the rest because the fingerprint changes with every edit.
#ifndef WIRE_BUILD_SOURCE_HASH
#define WIRE_BUILD_SOURCE_HASH "unknown"
#endif

#ifndef WIRE_BUILD_VERSION
#define WIRE_BUILD_VERSION "unknown"
#endif

EMSCRIPTEN_BINDINGS(wire_build_info) {
  emscripten::function("wireBuildSourceHash", +[] { return std::string(WIRE_BUILD_SOURCE_HASH); });
  emscripten::function("wireBuildVersion", +[] { return std::string(WIRE_BUILD_VERSION); });
}
