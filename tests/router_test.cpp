#include <gtest/gtest.h>

#include "ribbonroute/checker.hpp"
#include "ribbonroute/router.hpp"

using namespace rr;

namespace {

Result run(const Design& d, Mode mode, IndexKind index = IndexKind::kInterval) {
  RouterConfig c;
  c.mode = mode;
  c.index = index;
  return route(d, c);
}

std::string first(const Report& r) { return r.violations.empty() ? "" : r.violations.front(); }

}  // namespace

// A block in front of some bits only: routed alone, the free bits go straight and the rest detour.
TEST(Router, PerBitSplitsABusThatRibbonKeepsTogether) {
  Design d;
  d.width = d.height = 40;
  d.separation = {1, 1, 2, 2};
  d.buses = {{4, {3, 16, 0}, {36, 16, 0}}};
  d.obstacles = {{0, 18, 12, 20, 18}};
  const auto per_bit = check(d, run(d, Mode::kPerBit).paths);
  const auto ribbon = check(d, run(d, Mode::kRibbon).paths);
  EXPECT_EQ(per_bit.buses_routed, 1);
  EXPECT_EQ(per_bit.topology_breaks, 1);
  EXPECT_EQ(ribbon.buses_routed, 1) << first(ribbon);
  EXPECT_EQ(ribbon.topology_breaks, 0);
  EXPECT_TRUE(ribbon.violations.empty()) << first(ribbon);
}

// Fuzz over shapes of design; the checker is independent of the router.
TEST(Router, RandomDesignsAreAlwaysLegalAndRibbonsNeverSplit) {
  int routed = 0, total = 0;
  for (std::uint64_t seed = 100; seed < 140; ++seed) {
    GeneratorConfig g;
    g.size = 48;
    g.buses = 3 + static_cast<int>(seed % 3);
    g.bus_width = 1 + static_cast<int>(seed % 4);
    g.obstacles = static_cast<int>(seed % 5) * 4;
    g.separation = seed % 2 ? std::vector<int>{1, 1, 2, 2} : std::vector<int>{2, 1, 3};
    const auto d = generate(seed, g);
    for (auto mode : {Mode::kPerBit, Mode::kRibbon}) {
      const auto r = check(d, run(d, mode).paths);
      ASSERT_TRUE(r.violations.empty()) << "seed " << seed << ": " << first(r);
      if (mode == Mode::kRibbon) {
        EXPECT_EQ(r.topology_breaks, 0) << "seed " << seed;
        routed += r.buses_routed, total += g.buses;
      }
    }
  }
  EXPECT_GT(routed * 2, total) << "the property is empty if little gets routed";
}

TEST(Router, IndexChoiceDoesNotChangeTheRoutes) {
  GeneratorConfig g;
  g.size = 48;
  for (std::uint64_t seed = 1; seed <= 5; ++seed) {
    const auto d = generate(seed, g);
    const auto a = run(d, Mode::kRibbon, IndexKind::kLinear), b = run(d, Mode::kRibbon, IndexKind::kInterval);
    EXPECT_EQ(a.paths, b.paths) << "seed " << seed;
    EXPECT_EQ(a.spacing_queries, b.spacing_queries);
  }
}

TEST(Router, NegotiationRoutesMoreThanOneGreedyPass) {
  int greedy = 0, negotiated = 0;
  for (std::uint64_t seed = 1; seed <= 8; ++seed) {
    GeneratorConfig g;
    g.size = 48;
    const auto d = generate(seed, g);
    RouterConfig c;
    negotiated += check(d, route(d, c).paths).buses_routed;
    c.max_iterations = 0;
    greedy += check(d, route(d, c).paths).buses_routed;
  }
  EXPECT_GT(negotiated, greedy);
}

TEST(Router, WalledOffBusIsReportedUnrouted) {
  Design d;
  d.width = d.height = 30;
  d.separation = {1, 1};
  d.buses = {{2, {3, 10, 0}, {26, 10, 0}}};
  d.obstacles = {{0, 15, 0, 15, 29}, {1, 15, 0, 15, 29}};
  const auto result = run(d, Mode::kRibbon);
  EXPECT_TRUE(result.paths[0][0].empty());
  EXPECT_EQ(check(d, result.paths).buses_routed, 0);
}

TEST(Design, BadInputThrows) {
  Design d;
  EXPECT_THROW(route(d, {}), std::invalid_argument);
  GeneratorConfig g;
  g.size = 10;
  g.bus_width = 8;
  EXPECT_THROW(generate(1, g), std::invalid_argument);
  g = {};
  g.buses = 500;
  EXPECT_THROW(generate(1, g), std::runtime_error);
}
