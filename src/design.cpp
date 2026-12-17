#include "ribbonroute/design.hpp"

#include <algorithm>
#include <cstdlib>
#include <random>
#include <stdexcept>

namespace rr {

int Design::pitch() const { return *std::max_element(separation.begin(), separation.end()); }

void validate(const Design& d) {
  auto fail = [](const char* why) { throw std::invalid_argument(why); };
  if (d.width <= 0 || d.height <= 0) fail("grid must be non-empty");
  if (d.layers() < 2) fail("need at least two layers");
  for (int s : d.separation)
    if (s < 1) fail("separation must be at least 1");
  auto inside = [&](int x, int y) { return x >= 0 && y >= 0 && x < d.width && y < d.height; };
  for (const auto& r : d.obstacles)
    if (r.layer < 0 || r.layer >= d.layers() || !inside(r.x0, r.y0) || !inside(r.x1, r.y1) ||
        r.x0 > r.x1 || r.y0 > r.y1)
      fail("obstacle outside the grid");
  for (const auto& b : d.buses) {
    if (b.width < 1) fail("bus width must be positive");
    const int span = (b.width - 1) * d.pitch();
    for (const auto& p : {b.source, b.target})
      if (p.layer != 0 || !inside(p.x, p.y) || !inside(p.x, p.y + span)) fail("pin outside the grid");
    if (b.source.x == b.target.x && std::abs(b.source.y - b.target.y) <= span)
      fail("source and target pins overlap");
  }
}

Design generate(std::uint64_t seed, const GeneratorConfig& c) {
  Design d;
  d.width = d.height = c.size;
  d.separation = c.separation;
  validate(d);
  const int span = (c.bus_width - 1) * d.pitch();
  if (c.buses < 0 || c.obstacles < 0 || c.max_obstacle < 1 || c.bus_width < 1 ||
      span + 4 >= c.size || c.max_obstacle >= c.size)
    throw std::invalid_argument("generator config does not fit the grid");

  // std::uniform_int_distribution differs between standard libraries; modulo keeps seeds portable.
  std::mt19937_64 rng(seed);
  auto pick = [&](int lo, int hi) { return lo + static_cast<int>(rng() % static_cast<std::uint64_t>(hi - lo + 1)); };

  for (int i = 0; i < c.obstacles; ++i) {
    const int w = pick(1, c.max_obstacle), h = pick(1, c.max_obstacle);
    const int x = pick(0, c.size - w), y = pick(0, c.size - h);
    d.obstacles.push_back({pick(0, d.layers() - 1), x, y, x + w - 1, y + h - 1});
  }

  const int margin = d.pitch() + 1;
  std::vector<Rect> pins;
  auto place = [&](int xlo, int xhi) {
    for (int attempt = 0; attempt < 5000; ++attempt) {
      const int x = pick(xlo, xhi), y = pick(1, c.size - span - 2);
      const Rect r{0, x, y, x, y + span};
      auto near = [&](const Rect& o) {
        return o.layer == 0 && o.x0 - margin <= r.x1 && r.x0 <= o.x1 + margin &&
               o.y0 - margin <= r.y1 && r.y0 <= o.y1 + margin;
      };
      if (std::any_of(pins.begin(), pins.end(), near) ||
          std::any_of(d.obstacles.begin(), d.obstacles.end(), near))
        continue;
      pins.push_back(r);
      return Point{x, y, 0};
    }
    throw std::runtime_error("could not place pins; use fewer buses or a larger grid");
  };
  for (int i = 0; i < c.buses; ++i) {
    Bus b;
    b.width = c.bus_width;
    b.source = place(1, c.size * 2 / 5);
    b.target = place(c.size * 3 / 5, c.size - 2);
    d.buses.push_back(b);
  }
  validate(d);
  return d;
}

}  // namespace rr
