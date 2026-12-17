#pragma once
#include <string>
#include <vector>

#include "ribbonroute/design.hpp"

namespace rr {

// Judges finished polylines cell by cell. Shares no geometry code with the router on purpose.
struct Report {
  std::vector<std::string> violations;  // empty = every routed bit is legal
  int buses_routed = 0;                 // all bits present
  int topology_breaks = 0;              // fully routed buses whose bits take different layers or turns
  long wirelength = 0;                  // over fully routed buses, in grid steps
  long vias = 0;
};

Report check(const Design& design, const std::vector<std::vector<std::vector<Point>>>& paths);

}  // namespace rr
