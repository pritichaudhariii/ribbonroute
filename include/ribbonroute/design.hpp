#pragma once
#include <cstdint>
#include <vector>

namespace rr {

// Even layers run horizontally (track = y, position = x); odd layers run vertically.
inline bool horizontal(int layer) { return layer % 2 == 0; }

struct Point {
  int x = 0, y = 0, layer = 0;
  bool operator==(const Point& o) const { return x == o.x && y == o.y && layer == o.layer; }
};

struct Rect {
  int layer = 0, x0 = 0, y0 = 0, x1 = 0, y1 = 0;  // inclusive
};

// Pins sit on layer 0. Bit i is at (source.x, source.y + i * pitch), likewise for the target.
struct Bus {
  int width = 1;
  Point source, target;
};

struct Design {
  int width = 0, height = 0;
  // separation[l]: minimum centre distance, in tracks, between two nets on layer l. 1 = adjacent allowed.
  std::vector<int> separation;
  std::vector<Rect> obstacles;
  std::vector<Bus> buses;

  int layers() const { return static_cast<int>(separation.size()); }
  // One pitch for every layer keeps the ribbon rigid when it changes layer.
  int pitch() const;
};

struct GeneratorConfig {
  int size = 64;
  std::vector<int> separation{1, 1, 2, 2};
  int buses = 8, bus_width = 4, obstacles = 14, max_obstacle = 10;
};

// Deterministic across platforms. Throws std::invalid_argument on unusable configs and
// std::runtime_error if the pins do not fit.
Design generate(std::uint64_t seed, const GeneratorConfig& config);

// Throws std::invalid_argument describing the first problem.
void validate(const Design& design);

}  // namespace rr
