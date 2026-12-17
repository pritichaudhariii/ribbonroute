#include "ribbonroute/checker.hpp"

#include <cstdlib>
#include <map>
#include <set>
#include <tuple>

namespace rr {
namespace {

int sign(int v) { return (v > 0) - (v < 0); }

}  // namespace

Report check(const Design& d, const std::vector<std::vector<std::vector<Point>>>& paths) {
  Report rep;
  constexpr int kObstacle = -1, kEmpty = -2;
  std::vector<int> grid(static_cast<std::size_t>(d.width) * d.height * d.layers(), kEmpty);
  auto at = [&](int x, int y, int l) -> int& { return grid[(static_cast<std::size_t>(l) * d.height + y) * d.width + x]; };
  auto inside = [&](int x, int y, int l) { return x >= 0 && y >= 0 && l >= 0 && x < d.width && y < d.height && l < d.layers(); };
  for (const auto& r : d.obstacles)
    for (int x = r.x0; x <= r.x1; ++x)
      for (int y = r.y0; y <= r.y1; ++y) at(x, y, r.layer) = kObstacle;

  if (paths.size() != d.buses.size()) {
    rep.violations.push_back("wrong number of buses");
    return rep;
  }

  // Pins are metal even when their net is unrouted, so claim them first.
  std::vector<int> first_net;
  int nets = 0;
  for (const auto& b : d.buses) {
    first_net.push_back(nets);
    for (int i = 0; i < b.width; ++i, ++nets)
      for (const auto& p : {b.source, b.target}) at(p.x, p.y + i * d.pitch(), 0) = nets;
  }

  for (std::size_t b = 0; b < paths.size(); ++b) {
    const auto& bus = d.buses[b];
    if (static_cast<int>(paths[b].size()) != bus.width) {
      rep.violations.push_back("bus " + std::to_string(b) + ": wrong number of bits");
      continue;
    }
    std::set<std::vector<std::tuple<int, int, int, int>>> topologies;
    bool complete = true;
    long length = 0, vias = 0;
    for (int bit = 0; bit < bus.width; ++bit) {
      const auto& path = paths[b][bit];
      if (path.empty()) {
        complete = false;
        continue;
      }
      const int net = first_net[b] + bit;
      const std::string name = "bus " + std::to_string(b) + " bit " + std::to_string(bit) + ": ";
      const int offset = bit * d.pitch();
      if (!(path.front() == Point{bus.source.x, bus.source.y + offset, 0}) ||
          !(path.back() == Point{bus.target.x, bus.target.y + offset, 0}))
        rep.violations.push_back(name + "does not connect its pins");

      std::vector<std::tuple<int, int, int, int>> turns;
      auto claim = [&](const Point& p) {
        if (!inside(p.x, p.y, p.layer)) {
          rep.violations.push_back(name + "leaves the grid");
          return;
        }
        int& cell = at(p.x, p.y, p.layer);
        if (cell != kEmpty && cell != net) rep.violations.push_back(name + (cell == kObstacle ? "hits an obstacle" : "shorts to another net"));
        else cell = net;
      };
      claim(path.front());
      for (std::size_t i = 1; i < path.size(); ++i) {
        Point p = path[i - 1];
        const Point q = path[i];
        const int dx = sign(q.x - p.x), dy = sign(q.y - p.y), dl = sign(q.layer - p.layer);
        if (std::abs(dx) + std::abs(dy) + std::abs(dl) != 1) {
          rep.violations.push_back(name + "has a step that is not along one axis");
          break;
        }
        if ((dx != 0 && p.layer % 2 != 0) || (dy != 0 && p.layer % 2 != 1))
          rep.violations.push_back(name + "runs against the layer's direction");
        const auto turn = std::make_tuple(p.layer, dx, dy, dl);
        if (turns.empty() || turns.back() != turn) turns.push_back(turn);
        while (!(p == q)) {
          p.x += dx, p.y += dy, p.layer += dl;
          claim(p);
          (dl != 0 ? vias : length) += 1;
        }
      }
      topologies.insert(turns);
    }
    if (complete) {
      ++rep.buses_routed;
      rep.topology_breaks += topologies.size() > 1;
      rep.wirelength += length;
      rep.vias += vias;
    }
  }

  for (int l = 0; l < d.layers(); ++l) {
    const int reach = d.separation[l] - 1;
    for (int y = 0; y < d.height; ++y)
      for (int x = 0; x < d.width; ++x) {
        const int me = at(x, y, l);
        if (me < 0) continue;
        for (int v = y - reach; v <= y + reach; ++v)
          for (int u = x - reach; u <= x + reach; ++u)
            if (inside(u, v, l) && at(u, v, l) != kEmpty && at(u, v, l) != me)
              rep.violations.push_back("net " + std::to_string(me) + " too close to " + std::to_string(at(u, v, l)) + " on layer " + std::to_string(l));
      }
  }
  return rep;
}

}  // namespace rr
