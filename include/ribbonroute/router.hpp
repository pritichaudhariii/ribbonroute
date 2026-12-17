#pragma once
#include <cstdint>
#include <vector>

#include "ribbonroute/design.hpp"
#include "ribbonroute/spacing_index.hpp"

namespace rr {

enum class Mode { kPerBit, kRibbon };

struct RouterConfig {
  Mode mode = Mode::kRibbon;
  IndexKind index = IndexKind::kInterval;
  double via_cost = 4.0;
  int max_iterations = 25;
};

// paths[bus][bit] is the bit's polyline from source to target pin; empty means unrouted.
struct Result {
  std::vector<std::vector<std::vector<Point>>> paths;
  int iterations = 0;
  std::uint64_t spacing_queries = 0;
};

Result route(const Design& design, const RouterConfig& config);

}  // namespace rr
