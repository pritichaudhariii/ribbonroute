#include "ribbonroute/router.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <memory>
#include <numeric>
#include <queue>

namespace rr {
namespace {

using Path = std::vector<Point>;

// One thing the search moves as a unit: a whole bus in ribbon mode, one bit in per-bit mode.
struct Task {
  int bus = 0, first_bit = 0, bits = 1;
  Point source, target;
  std::vector<Path> paths;
  std::vector<Shape> shapes;
  bool routed() const { return !paths.empty(); }
};

int track_of(int layer, int x, int y) { return horizontal(layer) ? y : x; }
int along_of(int layer, int x, int y) { return horizontal(layer) ? x : y; }

// One shape per visit to a layer: inside a visit the path only moves in the preferred direction.
std::vector<Shape> shapes_of(const Path& path, int owner) {
  std::vector<Shape> out;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const auto& p = path[i];
    const int a = along_of(p.layer, p.x, p.y);
    if (i == 0 || path[i - 1].layer != p.layer) out.push_back({p.layer, track_of(p.layer, p.x, p.y), a, a, owner, false});
    out.back().lo = std::min(out.back().lo, a);
    out.back().hi = std::max(out.back().hi, a);
  }
  return out;
}

Path simplify(const Path& in) {
  Path out;
  for (const auto& p : in) {
    if (!out.empty() && out.back() == p) continue;
    if (out.size() >= 2) {
      const auto &a = out[out.size() - 2], &b = out.back();
      if (a.layer == b.layer && b.layer == p.layer) {
        out.back() = p;
        continue;
      }
    }
    out.push_back(p);
  }
  return out;
}

// The middle of a ribbon path is rigid: bit i is the reference path shifted by
// (side * i * pitch, i * pitch). Every bit therefore takes the same turns on the same layers.
// Near the pins the ribbon is a column instead, because pins line up in one. The leave and arrive
// phases cover that: an optional via stack on the pins, then one horizontal run to the first turn.
enum Phase { kLeave = 0, kMiddle = 1, kArrive = 2 };

class Router {
 public:
  Router(const Design& d, const RouterConfig& c)
      : d_(d), c_(c), pitch_(d.pitch()), cells_(static_cast<std::size_t>(d.width) * d.height),
        index_(make_index(c.index, d.separation, std::max(d.width, d.height))),
        history_(cells_ * d.layers(), 0.0f), nodes_(cells_ * d.layers() * 6), banned_(cells_ * 2, 0) {
    for (std::size_t b = 0; b < d.buses.size(); ++b) {
      const auto& bus = d.buses[b];
      const int parts = c.mode == Mode::kRibbon ? 1 : bus.width;
      for (int p = 0; p < parts; ++p) {
        Task t;
        t.bus = static_cast<int>(b);
        t.first_bit = p;
        t.bits = bus.width / parts;
        t.source = {bus.source.x, bus.source.y + p * pitch_, 0};
        t.target = {bus.target.x, bus.target.y + p * pitch_, 0};
        tasks_.push_back(t);
      }
    }
    for (const auto& r : d.obstacles) {
      const bool h = horizontal(r.layer);
      for (int t = h ? r.y0 : r.x0; t <= (h ? r.y1 : r.x1); ++t)
        index_->insert({r.layer, t, h ? r.x0 : r.y0, h ? r.x1 : r.y1, -1, true});
    }
    for (std::size_t i = 0; i < tasks_.size(); ++i)
      for (int b = 0; b < tasks_[i].bits; ++b)
        for (const auto& p : {tasks_[i].source, tasks_[i].target})
          index_->insert({0, p.y + b * pitch_, p.x, p.x, static_cast<int>(i), true});
  }

  Result run() {
    std::vector<int> order(tasks_.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return distance(tasks_[a]) < distance(tasks_[b]); });

    Result result;
    std::vector<int> todo = order;
    present_ = 2.0;
    while (!todo.empty() && result.iterations < c_.max_iterations) {
      ++result.iterations;
      for (int i : todo) {
        rip_up(i);
        search_and_commit(i);
      }
      todo.clear();
      for (int i : order)
        if (charge_conflicts(i)) todo.push_back(i);
      present_ *= 1.6;
    }
    finish_legally(order);

    for (const auto& b : d_.buses) result.paths.emplace_back(b.width);
    for (const auto& t : tasks_)
      for (std::size_t b = 0; b < t.paths.size(); ++b) result.paths[t.bus][t.first_bit + b] = t.paths[b];
    result.spacing_queries = queries_;
    return result;
  }

 private:
  struct Node {
    float cost = 0;
    std::uint32_t stamp = 0;
    std::uint32_t parent = 0;
    bool closed = false;
  };
  struct State {
    int side, phase, x, y, layer;
  };
  static constexpr double kBlocked = std::numeric_limits<double>::infinity();

  static int distance(const Task& t) { return std::abs(t.source.x - t.target.x) + std::abs(t.source.y - t.target.y); }

  std::uint32_t encode(const State& s) const {
    return static_cast<std::uint32_t>((((s.side * 3 + s.phase) * d_.layers() + s.layer) * cells_) + static_cast<std::size_t>(s.y) * d_.width + s.x);
  }
  State decode(std::uint32_t id) const {
    const int cell = static_cast<int>(id % cells_), rest = static_cast<int>(id / cells_);
    const int top = rest / d_.layers();
    return {top / 3, top % 3, cell % d_.width, cell / d_.width, rest % d_.layers()};
  }
  bool inside(int x, int y) const { return x >= 0 && y >= 0 && x < d_.width && y < d_.height; }

  // Extra cost of covering (x0..x1, y) on a horizontal layer or one point on any layer.
  double cover(int owner, int layer, int x0, int x1, int y) {
    if (x0 > x1) std::swap(x0, x1);
    if (!inside(x0, y) || !inside(x1, y)) return kBlocked;
    ++queries_;
    const int track = track_of(layer, x0, y);
    const Hit hit = horizontal(layer) ? index_->query(layer, track, x0, x1, owner) : index_->query(layer, track, y, y, owner);
    if (hit == Hit::kFixed || (hit == Hit::kRoute && hard_only_)) return kBlocked;
    double cost = hit == Hit::kRoute ? present_ : 0.0;
    for (int x = x0; x <= x1; ++x) cost += history_[(layer * static_cast<std::size_t>(d_.height) + y) * d_.width + x];
    return cost;
  }

  double cover_ribbon(int owner, const Task& t, const State& s) {
    const int dx = s.phase == kMiddle ? (s.side ? pitch_ : -pitch_) : 0;
    double cost = 0;
    for (int b = 0; b < t.bits && cost < kBlocked; ++b)
      cost += cover(owner, s.layer, s.x + b * dx, s.x + b * dx, s.y + b * pitch_);
    return cost;
  }

  // Horizontal stubs between the pin-aligned column and the staircase where the ribbon turns.
  double cover_corner(int owner, const Task& t, const State& s) {
    const int dx = s.side ? pitch_ : -pitch_;
    double cost = 0;
    for (int b = 0; b < t.bits && cost < kBlocked; ++b) cost += cover(owner, s.layer, s.x, s.x + b * dx, s.y + b * pitch_);
    return cost;
  }

  double heuristic(const Task& t, const State& s) const {
    return std::abs(s.x - t.target.x) + std::abs(s.y - t.target.y) + c_.via_cost * s.layer;
  }

  // Returns bit 0's path state by state, or nothing.
  std::vector<State> search(int owner) {
    const Task& t = tasks_[owner];
    ++stamp_;
    struct Open {
      float f, g;
      std::uint32_t id;
      bool operator<(const Open& o) const { return f != o.f ? f > o.f : (g != o.g ? g < o.g : id > o.id); }
    };
    std::priority_queue<Open> open;
    auto push = [&](const State& s, double g, std::uint32_t parent) {
      const auto id = encode(s);
      auto& n = nodes_[id];
      if (n.stamp == stamp_ && (n.closed || n.cost <= g)) return;
      n = {static_cast<float>(g), stamp_, parent, false};
      open.push({static_cast<float>(g + heuristic(t, s)), n.cost, id});
    };
    for (int side = 0; side < (t.bits > 1 ? 2 : 1); ++side) {
      const State s{side, kLeave, t.source.x, t.source.y, 0};
      push(s, 0, encode(s));
    }
    // A run next to the pins must be longer than the staircase, or some bit would double back.
    const int min_run = t.bits > 1 ? (t.bits - 1) * pitch_ + 1 : 0;

    while (!open.empty()) {
      const auto top = open.top();
      open.pop();
      auto& n = nodes_[top.id];
      if (n.closed) continue;
      n.closed = true;
      const double g = n.cost;
      const State s = decode(top.id);
      if (s.phase != kMiddle && s.layer == 0 && s.x == t.target.x && s.y == t.target.y) return trace(top.id);

      auto step = [&](State next, double base) {
        if (!inside(next.x, next.y)) return;
        const auto& seen = nodes_[encode(next)];
        if (seen.stamp == stamp_ && (seen.closed || seen.cost <= g + base)) return;
        const double extra = cover_ribbon(owner, t, next);
        if (extra < kBlocked) push(next, g + base + extra, top.id);
      };
      const bool may_turn = !banned_[s.side * cells_ + static_cast<std::size_t>(s.y) * d_.width + s.x];

      auto via = [&](int phase, double extra) {
        if (s.layer > 0) step({s.side, phase, s.x, s.y, s.layer - 1}, c_.via_cost + extra);
        if (s.layer + 1 < d_.layers()) step({s.side, phase, s.x, s.y, s.layer + 1}, c_.via_cost + extra);
      };
      const bool flat = horizontal(s.layer);

      if (s.phase == kMiddle) {
        const int dx = flat ? 1 : 0, dy = 1 - dx;
        step({s.side, kMiddle, s.x + dx, s.y + dy, s.layer}, 1);
        step({s.side, kMiddle, s.x - dx, s.y - dy, s.layer}, 1);
        if (may_turn) via(kMiddle, 0);
        if (may_turn && !flat && s.y == t.target.y && std::abs(s.x - t.target.x) >= min_run)
          for (int layer : {s.layer - 1, s.layer + 1}) {
            if (layer >= d_.layers()) continue;
            const State next{s.side, kArrive, s.x, s.y, layer};
            const double corner = cover_corner(owner, t, next);
            if (corner < kBlocked) step(next, c_.via_cost + corner);
          }
        continue;
      }
      const bool over_target = s.x == t.target.x && s.y == t.target.y;
      if (may_turn && (over_target || (s.phase == kLeave && s.x == t.source.x))) via(s.phase, 0);
      if (!flat) continue;
      if (s.phase == kArrive) {
        if (!over_target) step({s.side, kArrive, s.x + (t.target.x > s.x ? 1 : -1), s.y, s.layer}, 1);
        continue;
      }
      step({s.side, kLeave, s.x + 1, s.y, s.layer}, 1);
      step({s.side, kLeave, s.x - 1, s.y, s.layer}, 1);
      if (may_turn && std::abs(s.x - t.source.x) >= min_run) {
        const double corner = cover_corner(owner, t, s);
        if (corner < kBlocked) via(kMiddle, corner);
      }
    }
    return {};
  }

  // Unsimplified path, one state per step.
  std::vector<State> trace(std::uint32_t id) const {
    std::vector<State> path{decode(id)};
    while (nodes_[id].parent != id) path.push_back(decode(id = nodes_[id].parent));
    std::reverse(path.begin(), path.end());
    return path;
  }

  Path bit_path(const std::vector<State>& states, int bit) const {
    const int dx = states.front().side ? pitch_ : -pitch_;
    Path out;
    for (std::size_t i = 0; i < states.size(); ++i) {
      const auto& s = states[i];
      // The staircase starts and ends at the turn itself, one state outside the middle phase.
      const bool stairs = s.phase == kMiddle || (i > 0 && states[i - 1].phase == kMiddle) ||
                          (i + 1 < states.size() && states[i + 1].phase == kMiddle);
      out.push_back({s.x + (stairs ? bit * dx : 0), s.y + bit * pitch_, s.layer});
    }
    return simplify(out);
  }

  // Bits of one ribbon can touch when it jogs by less than its own width. The search state does not
  // hold the path's past, so this is checked afterwards and the turns involved are banned.
  bool ban_self_conflicts(int side, const std::vector<Path>& bits) {
    std::vector<std::vector<Shape>> shapes;
    for (const auto& p : bits) shapes.push_back(shapes_of(p, 0));
    const Path& ref = bits.front();
    std::vector<Point> corner;  // where the reference leaves visit k
    for (std::size_t i = 0; i + 1 < ref.size(); ++i)
      if (ref[i].layer != ref[i + 1].layer) corner.push_back(ref[i]);
    bool found = false;
    for (std::size_t a = 0; a < shapes.size(); ++a)
      for (std::size_t b = a + 1; b < shapes.size(); ++b)
        for (std::size_t i = 0; i < shapes[a].size(); ++i)
          for (std::size_t j = 0; j < shapes[b].size(); ++j) {
            const auto &s = shapes[a][i], &u = shapes[b][j];
            if (s.layer != u.layer) continue;
            const int sep = d_.separation[s.layer];
            if (std::abs(s.track - u.track) >= sep || s.lo - u.hi >= sep || u.lo - s.hi >= sep) continue;
            found = true;
            const auto& c = corner.at(std::min(i, j));
            banned_[side * cells_ + static_cast<std::size_t>(c.y) * d_.width + c.x] = 1;
          }
    return found;
  }

  void search_and_commit(int i) {
    auto& t = tasks_[i];
    std::fill(banned_.begin(), banned_.end(), 0);
    for (int attempt = 0; attempt < 60; ++attempt) {
      const auto states = search(i);
      if (states.empty()) return;
      std::vector<Path> bits;
      for (int b = 0; b < t.bits; ++b) bits.push_back(bit_path(states, b));
      if (ban_self_conflicts(states.front().side, bits)) continue;
      t.paths = std::move(bits);
      for (const auto& p : t.paths)
        for (const auto& s : shapes_of(p, i)) t.shapes.push_back(s);
      for (const auto& s : t.shapes) index_->insert(s);
      return;
    }
  }

  void rip_up(int i) {
    for (const auto& s : tasks_[i].shapes) index_->erase(s);
    tasks_[i].shapes.clear();
    tasks_[i].paths.clear();
  }

  int conflicts(int i, bool charge) {
    int count = 0;
    for (const auto& s : tasks_[i].shapes)
      for (int a = s.lo; a <= s.hi; ++a) {
        ++queries_;
        if (index_->query(s.layer, s.track, a, a, i) == Hit::kClear) continue;
        ++count;
        const int x = horizontal(s.layer) ? a : s.track, y = horizontal(s.layer) ? s.track : a;
        if (charge) history_[(s.layer * static_cast<std::size_t>(d_.height) + y) * d_.width + x] += 1.0f;
      }
    return count;
  }
  bool charge_conflicts(int i) { return conflicts(i, true) > 0; }

  // Whatever negotiation could not settle is dropped, then retried with other routes as walls.
  void finish_legally(const std::vector<int>& order) {
    for (;;) {
      int worst = -1, most = 0;
      for (int i : order)
        if (const int n = conflicts(i, false); n > most) most = n, worst = i;
      if (worst < 0) break;
      rip_up(worst);
    }
    hard_only_ = true;
    for (int i : order)
      if (!tasks_[i].routed()) search_and_commit(i);
  }

  const Design& d_;
  RouterConfig c_;
  int pitch_;
  std::size_t cells_;
  std::unique_ptr<SpacingIndex> index_;
  std::vector<float> history_;
  std::vector<Node> nodes_;
  std::vector<char> banned_;
  std::vector<Task> tasks_;
  std::uint32_t stamp_ = 0;
  std::uint64_t queries_ = 0;
  double present_ = 0;
  bool hard_only_ = false;
};

}  // namespace

Result route(const Design& design, const RouterConfig& config) {
  validate(design);
  return Router(design, config).run();
}

}  // namespace rr
