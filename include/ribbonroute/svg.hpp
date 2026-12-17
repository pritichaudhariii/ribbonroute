#pragma once
#include <ostream>
#include <vector>

#include "ribbonroute/design.hpp"

namespace rr {
void write_svg(std::ostream& out, const Design& design, const std::vector<std::vector<std::vector<Point>>>& paths);
}
