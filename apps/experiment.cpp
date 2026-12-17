// Per-bit against ribbon on 30 seeded designs, then linear against interval index on one larger design.
// --check runs a smaller version and exits non-zero if the conclusions do not hold.
#include <chrono>
#include <cstdio>
#include <string>

#include "ribbonroute/checker.hpp"
#include "ribbonroute/router.hpp"

namespace {

struct Run {
  rr::Result result;
  rr::Report report;
  double seconds;
};

Run run(const rr::Design& d, rr::Mode mode, rr::IndexKind index) {
  rr::RouterConfig c;
  c.mode = mode;
  c.index = index;
  const auto t0 = std::chrono::steady_clock::now();
  auto result = rr::route(d, c);
  const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  auto report = rr::check(d, result.paths);
  return {std::move(result), std::move(report), s};
}

struct Total {
  int designs_broken = 0, broken = 0, routed = 0, designs_complete = 0;
  long wirelength = 0, vias = 0;
  std::size_t violations = 0;
};

}  // namespace

int main(int argc, char** argv) {
  const bool quick = argc > 1 && std::string(argv[1]) == "--check";
  if (argc > 2 || (argc == 2 && !quick)) return std::fprintf(stderr, "usage: rr_experiment [--check]\n"), 1;
  const int designs = quick ? 8 : 30;
  const rr::GeneratorConfig small;

  std::printf("Part 1: %d designs, %dx%d, 4 layers, %d buses of %d bits, %d obstacles, seeds 1-%d\n\n", designs, small.size,
              small.size, small.buses, small.bus_width, small.obstacles, designs);
  std::printf("seed | per-bit: routed broken wire vias | ribbon: routed broken wire vias\n");
  // Wirelength and vias are only comparable where both modes finished everything.
  Total total[2];
  long both_wire[2] = {0, 0}, both_vias[2] = {0, 0};
  int both = 0;
  for (int seed = 1; seed <= designs; ++seed) {
    const auto d = rr::generate(static_cast<std::uint64_t>(seed), small);
    const Run r[2] = {run(d, rr::Mode::kPerBit, rr::IndexKind::kInterval), run(d, rr::Mode::kRibbon, rr::IndexKind::kInterval)};
    for (int m = 0; m < 2; ++m) {
      const auto& p = r[m].report;
      total[m].designs_broken += p.topology_breaks > 0;
      total[m].broken += p.topology_breaks;
      total[m].routed += p.buses_routed;
      total[m].designs_complete += p.buses_routed == small.buses;
      total[m].violations += p.violations.size();
    }
    if (r[0].report.buses_routed == small.buses && r[1].report.buses_routed == small.buses) {
      ++both;
      for (int m = 0; m < 2; ++m) both_wire[m] += r[m].report.wirelength, both_vias[m] += r[m].report.vias;
    }
    std::printf("%4d | %d %d %ld %ld | %d %d %ld %ld\n", seed, r[0].report.buses_routed, r[0].report.topology_breaks,
                r[0].report.wirelength, r[0].report.vias, r[1].report.buses_routed, r[1].report.topology_breaks,
                r[1].report.wirelength, r[1].report.vias);
  }
  const int buses = designs * small.buses;
  std::printf("\n%-44s %10s %10s\n", "", "per-bit", "ribbon");
  auto line = [](const std::string& name, long a, long b) { std::printf("%-44s %10ld %10ld\n", name.c_str(), a, b); };
  line("buses fully routed, of " + std::to_string(buses), total[0].routed, total[1].routed);
  line("designs fully routed, of " + std::to_string(designs), total[0].designs_complete, total[1].designs_complete);
  line("buses with a topology break", total[0].broken, total[1].broken);
  line("designs with a topology break", total[0].designs_broken, total[1].designs_broken);
  line("wirelength, " + std::to_string(both) + " designs both completed", both_wire[0], both_wire[1]);
  line("vias, same designs", both_vias[0], both_vias[1]);
  line("rule violations found by the checker", static_cast<long>(total[0].violations), static_cast<long>(total[1].violations));

  rr::GeneratorConfig large;
  large.size = quick ? 128 : 256;
  large.buses = quick ? 20 : 30;
  large.obstacles = quick ? 100 : 600;
  large.max_obstacle = 12;
  const auto d = rr::generate(1, large);
  const auto fast = run(d, rr::Mode::kRibbon, rr::IndexKind::kInterval);
  const auto slow = run(d, rr::Mode::kRibbon, rr::IndexKind::kLinear);
  const bool same = fast.result.paths == slow.result.paths && fast.result.spacing_queries == slow.result.spacing_queries;
  std::printf("\nPart 2: ribbon mode, %dx%d, %d buses of %d bits, %d obstacles, seed 1\n", large.size, large.size, large.buses,
              large.bus_width, large.obstacles);
  std::printf("buses routed      %d of %d\nspacing queries   %llu\nlinear scan       %.2f s\ninterval index    %.2f s\nspeedup           %.1fx\nidentical routes  %s\n",
              fast.report.buses_routed, large.buses, static_cast<unsigned long long>(fast.result.spacing_queries), slow.seconds,
              fast.seconds, slow.seconds / fast.seconds, same ? "yes" : "NO");

  const bool ok = total[0].violations + total[1].violations + fast.report.violations.size() == 0 && total[0].broken > 0 &&
                  total[1].broken == 0 && total[1].routed > 0 && same && slow.seconds > 1.5 * fast.seconds;
  std::printf("\nconclusions hold: %s\n", ok ? "yes" : "NO");
  return ok ? 0 : 1;
}
