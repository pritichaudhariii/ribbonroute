#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "ribbonroute/checker.hpp"
#include "ribbonroute/router.hpp"
#include "ribbonroute/svg.hpp"

namespace {

constexpr const char* kUsage =
    "usage: ribbonroute [--seed N] [--size N] [--buses N] [--bits N] [--obstacles N]\n"
    "                   [--mode ribbon|per-bit] [--index interval|linear] [--svg FILE]\n"
    "Exit: 0 all buses routed, 1 error, 2 some buses unrouted.\n";

int number(const std::string& text) {
  std::size_t used = 0;
  const int v = std::stoi(text, &used);
  if (used != text.size() || v < 0) throw std::invalid_argument("not a non-negative integer: " + text);
  return v;
}

}  // namespace

int main(int argc, char** argv) try {
  int seed = 1;
  rr::GeneratorConfig gen;
  rr::RouterConfig cfg;
  std::string svg;
  for (int i = 1; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--help") return std::cout << kUsage, 0;
    if (i + 1 >= argc) throw std::invalid_argument("missing value or unknown flag: " + flag);
    const std::string value = argv[++i];
    if (flag == "--seed") seed = number(value);
    else if (flag == "--size") gen.size = number(value);
    else if (flag == "--buses") gen.buses = number(value);
    else if (flag == "--bits") gen.bus_width = number(value);
    else if (flag == "--obstacles") gen.obstacles = number(value);
    else if (flag == "--svg") svg = value;
    else if (flag == "--mode" && value == "ribbon") cfg.mode = rr::Mode::kRibbon;
    else if (flag == "--mode" && value == "per-bit") cfg.mode = rr::Mode::kPerBit;
    else if (flag == "--index" && value == "interval") cfg.index = rr::IndexKind::kInterval;
    else if (flag == "--index" && value == "linear") cfg.index = rr::IndexKind::kLinear;
    else throw std::invalid_argument("bad flag or value: " + flag + " " + value);
  }
  const auto design = rr::generate(static_cast<std::uint64_t>(seed), gen);
  const auto result = rr::route(design, cfg);
  const auto report = rr::check(design, result.paths);
  for (const auto& v : report.violations) std::cerr << "violation: " << v << '\n';
  std::cout << "buses routed     " << report.buses_routed << " / " << design.buses.size() << "\ntopology breaks  "
            << report.topology_breaks << "\nwirelength       " << report.wirelength << "\nvias             " << report.vias
            << "\niterations       " << result.iterations << "\nspacing queries  " << result.spacing_queries << '\n';
  if (!svg.empty()) {
    std::ofstream out(svg);
    rr::write_svg(out, design, result.paths);
    if (!out.flush()) throw std::runtime_error("cannot write " + svg);
  }
  if (!report.violations.empty()) return 1;
  return report.buses_routed == static_cast<int>(design.buses.size()) ? 0 : 2;
} catch (const std::exception& e) {
  std::cerr << "error: " << e.what() << '\n' << kUsage;
  return 1;
}
