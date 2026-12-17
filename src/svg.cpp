#include "ribbonroute/svg.hpp"

namespace rr {

void write_svg(std::ostream& out, const Design& d, const std::vector<std::vector<std::vector<Point>>>& paths) {
  static const char* const kColor[] = {"#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#17becf"};
  constexpr int kScale = 10;
  auto color = [&](int l) { return kColor[l % 6]; };
  // SVG y grows downward; flip so the drawing matches layout viewers.
  auto px = [](int x) { return x * kScale + kScale / 2; };
  auto py = [&](int y) { return (d.height - 1 - y) * kScale + kScale / 2; };
  out << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 " << d.width * kScale << ' ' << d.height * kScale
      << "'><rect width='100%' height='100%' fill='white'/>\n";
  for (const auto& r : d.obstacles)
    out << "<rect x='" << r.x0 * kScale << "' y='" << (d.height - 1 - r.y1) * kScale << "' width='" << (r.x1 - r.x0 + 1) * kScale
        << "' height='" << (r.y1 - r.y0 + 1) * kScale << "' fill='" << color(r.layer) << "' fill-opacity='.2'/>\n";
  for (const auto& bus : paths)
    for (const auto& path : bus)
      for (std::size_t i = 1; i < path.size(); ++i) {
        const auto &a = path[i - 1], &b = path[i];
        if (a.layer == b.layer)
          out << "<line x1='" << px(a.x) << "' y1='" << py(a.y) << "' x2='" << px(b.x) << "' y2='" << py(b.y) << "' stroke='"
              << color(a.layer) << "' stroke-width='4'/>\n";
        else
          out << "<rect x='" << px(a.x) - 3 << "' y='" << py(a.y) - 3 << "' width='6' height='6'/>\n";
      }
  for (const auto& b : d.buses)
    for (int i = 0; i < b.width; ++i)
      for (const auto& p : {b.source, b.target})
        out << "<circle cx='" << px(p.x) << "' cy='" << py(p.y + i * d.pitch()) << "' r='4' fill='white' stroke='black'/>\n";
  out << "</svg>\n";
}

}  // namespace rr
