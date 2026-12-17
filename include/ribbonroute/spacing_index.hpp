#pragma once
#include <cstdint>
#include <memory>
#include <vector>

namespace rr {

struct Shape {
  int layer = 0, track = 0, lo = 0, hi = 0;  // inclusive span along the track
  int owner = 0;                             // shapes never conflict with their own owner
  bool fixed = false;                        // obstacles and pins: cannot be ripped up
  bool operator==(const Shape& o) const {
    return layer == o.layer && track == o.track && lo == o.lo && hi == o.hi && owner == o.owner &&
           fixed == o.fixed;
  }
};

enum class Hit { kClear, kRoute, kFixed };  // ordered by severity
enum class IndexKind { kLinear, kInterval };

// Answers one question: what is the worst thing closer than the layer's separation to this span?
class SpacingIndex {
 public:
  virtual ~SpacingIndex() = default;
  virtual void insert(const Shape& shape) = 0;
  virtual void erase(const Shape& shape) = 0;  // throws std::logic_error if absent
  virtual Hit query(int layer, int track, int lo, int hi, int owner) const = 0;
};

std::unique_ptr<SpacingIndex> make_index(IndexKind kind, std::vector<int> separation, int tracks);

}  // namespace rr
