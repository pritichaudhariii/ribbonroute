#include "ribbonroute/spacing_index.hpp"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace rr {
namespace {

Hit severity(const Shape& s) { return s.fixed ? Hit::kFixed : Hit::kRoute; }

class LinearIndex final : public SpacingIndex {
 public:
  explicit LinearIndex(std::vector<int> sep) : sep_(std::move(sep)), shapes_(sep_.size()) {}

  void insert(const Shape& s) override { shapes_.at(s.layer).push_back(s); }

  void erase(const Shape& s) override {
    auto& v = shapes_.at(s.layer);
    auto it = std::find(v.begin(), v.end(), s);
    if (it == v.end()) throw std::logic_error("erase: shape not in index");
    v.erase(it);
  }

  Hit query(int layer, int track, int lo, int hi, int owner) const override {
    const int sep = sep_[layer];
    Hit worst = Hit::kClear;
    for (const auto& s : shapes_[layer]) {
      if (s.owner == owner || std::abs(s.track - track) >= sep) continue;
      if (s.lo - hi >= sep || lo - s.hi >= sep) continue;
      if (s.fixed) return Hit::kFixed;
      worst = Hit::kRoute;
    }
    return worst;
  }

 private:
  std::vector<int> sep_;
  std::vector<std::vector<Shape>> shapes_;
};

// Each track holds its spans sorted by start, with the running maximum end. During negotiation
// spans may overlap, so start order alone cannot end the backward walk; the running maximum can.
class IntervalIndex final : public SpacingIndex {
 public:
  IntervalIndex(std::vector<int> sep, int tracks) : sep_(std::move(sep)), tracks_(tracks), rows_(sep_.size() * tracks) {}

  void insert(const Shape& s) override {
    auto& r = row(s.layer, s.track);
    auto it = std::upper_bound(r.begin(), r.end(), s.lo, [](int lo, const Entry& e) { return lo < e.shape.lo; });
    it = r.insert(it, Entry{s, 0});
    refresh(r, it - r.begin());
  }

  void erase(const Shape& s) override {
    auto& r = row(s.layer, s.track);
    auto it = std::find_if(r.begin(), r.end(), [&](const Entry& e) { return e.shape == s; });
    if (it == r.end()) throw std::logic_error("erase: shape not in index");
    const auto at = it - r.begin();
    r.erase(it);
    refresh(r, at);
  }

  Hit query(int layer, int track, int lo, int hi, int owner) const override {
    const int sep = sep_[layer];
    Hit worst = Hit::kClear;
    const int last = std::min(tracks_ - 1, track + sep - 1);
    for (int t = std::max(0, track - sep + 1); t <= last; ++t) {
      const auto& r = rows_[static_cast<std::size_t>(layer) * tracks_ + t];
      auto it = std::lower_bound(r.begin(), r.end(), hi + sep, [](const Entry& e, int v) { return e.shape.lo < v; });
      while (it != r.begin()) {
        --it;
        if (it->max_hi <= lo - sep) break;
        if (it->shape.owner == owner || it->shape.hi <= lo - sep) continue;
        worst = std::max(worst, severity(it->shape));
        if (worst == Hit::kFixed) return worst;
      }
    }
    return worst;
  }

 private:
  struct Entry {
    Shape shape;
    int max_hi;
  };
  using Row = std::vector<Entry>;

  Row& row(int layer, int track) {
    if (layer < 0 || track < 0 || track >= tracks_) throw std::out_of_range("shape outside the index");
    return rows_.at(static_cast<std::size_t>(layer) * tracks_ + track);
  }
  static void refresh(Row& r, std::ptrdiff_t from) {
    int best = from > 0 ? r[from - 1].max_hi : std::numeric_limits<int>::min();
    for (auto i = static_cast<std::size_t>(from); i < r.size(); ++i) r[i].max_hi = best = std::max(best, r[i].shape.hi);
  }

  std::vector<int> sep_;
  int tracks_;
  std::vector<Row> rows_;
};

}  // namespace

std::unique_ptr<SpacingIndex> make_index(IndexKind kind, std::vector<int> sep, int tracks) {
  if (kind == IndexKind::kLinear) return std::make_unique<LinearIndex>(std::move(sep));
  return std::make_unique<IntervalIndex>(std::move(sep), tracks);
}

}  // namespace rr
