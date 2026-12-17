#include <gtest/gtest.h>

#include "ribbonroute/checker.hpp"

using namespace rr;

namespace {

using Paths = std::vector<std::vector<std::vector<Point>>>;

Design two_wires(int separation) {
  Design d;
  d.width = d.height = 20;
  d.separation = {separation, separation};
  d.buses = {{1, {2, 5, 0}, {15, 5, 0}}, {1, {2, 8, 0}, {15, 8, 0}}};
  return d;
}
const std::vector<Point> kTop{{2, 8, 0}, {15, 8, 0}};
const std::vector<Point> kStraight{{2, 5, 0}, {15, 5, 0}};
std::vector<Point> detour(int y) {
  return {{2, 5, 0}, {6, 5, 0}, {6, 5, 1}, {6, y, 1}, {6, y, 0}, {10, y, 0}, {10, y, 1}, {10, 5, 1}, {10, 5, 0}, {15, 5, 0}};
}

}  // namespace

TEST(Checker, AcceptsLegalWiresAndMeasuresThem) {
  const auto r = check(two_wires(2), Paths{{detour(3)}, {kTop}});
  EXPECT_TRUE(r.violations.empty());
  EXPECT_EQ(r.buses_routed, 2);
  EXPECT_EQ(r.wirelength, 13 + 4 + 13);
  EXPECT_EQ(r.vias, 4);
}

TEST(Checker, RejectsShort) { EXPECT_FALSE(check(two_wires(1), Paths{{detour(8)}, {kTop}}).violations.empty()); }

TEST(Checker, RejectsSpacingOnlyWhenTheRuleNeedsIt) {
  EXPECT_TRUE(check(two_wires(1), Paths{{detour(7)}, {kTop}}).violations.empty());
  EXPECT_FALSE(check(two_wires(2), Paths{{detour(7)}, {kTop}}).violations.empty());
}

TEST(Checker, RejectsObstacleWrongDirectionAndOpenNet) {
  auto d = two_wires(1);
  d.obstacles = {{0, 9, 5, 9, 5}};
  EXPECT_FALSE(check(d, Paths{{kStraight}, {kTop}}).violations.empty());
  d.obstacles.clear();
  EXPECT_FALSE(check(d, Paths{{{{2, 5, 0}, {14, 5, 0}}}, {kTop}}).violations.empty());
  EXPECT_FALSE(check(d, Paths{{{{2, 5, 0}, {2, 3, 0}, {15, 3, 0}, {15, 5, 0}}}, {kTop}}).violations.empty());
}

TEST(Checker, CountsTopologyBreaksAndUnroutedBuses) {
  Design d = two_wires(1);
  d.buses = {{2, {2, 5, 0}, {15, 5, 0}}};
  const std::vector<Point> bit1{{2, 6, 0}, {15, 6, 0}};
  EXPECT_EQ(check(d, Paths{{kStraight, bit1}}).topology_breaks, 0);
  EXPECT_EQ(check(d, Paths{{detour(3), bit1}}).topology_breaks, 1);
  const auto partial = check(d, Paths{{kStraight, {}}});
  EXPECT_EQ(partial.buses_routed, 0);
  EXPECT_EQ(partial.topology_breaks, 0);
}
