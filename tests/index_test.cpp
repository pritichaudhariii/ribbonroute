#include <gtest/gtest.h>

#include <random>

#include "ribbonroute/spacing_index.hpp"

using namespace rr;

TEST(SpacingIndex, HonoursSeparationPerLayer) {
  for (auto kind : {IndexKind::kLinear, IndexKind::kInterval}) {
    auto idx = make_index(kind, {1, 3}, 32);
    idx->insert({0, 10, 5, 8, 1, false});
    idx->insert({1, 10, 5, 8, 1, false});
    EXPECT_EQ(idx->query(0, 10, 8, 8, 2), Hit::kRoute);
    EXPECT_EQ(idx->query(0, 10, 9, 9, 2), Hit::kClear);
    EXPECT_EQ(idx->query(0, 11, 5, 8, 2), Hit::kClear);
    EXPECT_EQ(idx->query(1, 12, 10, 12, 2), Hit::kRoute);
    EXPECT_EQ(idx->query(1, 12, 11, 12, 2), Hit::kClear);
    EXPECT_EQ(idx->query(1, 13, 5, 8, 2), Hit::kClear);
    EXPECT_EQ(idx->query(1, 10, 5, 8, 1), Hit::kClear) << "own shapes never conflict";
  }
}

TEST(SpacingIndex, FindsLongSpanHiddenBehindShortOnes) {
  auto idx = make_index(IndexKind::kInterval, {1}, 4);
  idx->insert({0, 1, 0, 50, 1, true});
  for (int x = 2; x < 20; x += 2) idx->insert({0, 1, x, x, 2, false});
  EXPECT_EQ(idx->query(0, 1, 40, 40, 3), Hit::kFixed);
}

TEST(SpacingIndex, EraseOfUnknownShapeThrows) {
  for (auto kind : {IndexKind::kLinear, IndexKind::kInterval}) {
    auto idx = make_index(kind, {1}, 4);
    EXPECT_THROW(idx->erase({0, 1, 0, 1, 1, false}), std::logic_error);
  }
}

// Random inserts, erases and queries: the two implementations must agree on every answer.
TEST(SpacingIndex, IntervalMatchesLinearUnderRandomEdits) {
  std::mt19937 rng(7);
  auto pick = [&](int n) { return static_cast<int>(rng() % static_cast<unsigned>(n)); };
  for (int round = 0; round < 40; ++round) {
    const std::vector<int> sep{1 + pick(4), 1 + pick(4)};
    auto linear = make_index(IndexKind::kLinear, sep, 24);
    auto interval = make_index(IndexKind::kInterval, sep, 24);
    std::vector<Shape> live;
    int hits = 0;
    for (int op = 0; op < 1500; ++op) {
      if (live.size() < 12 || (live.size() < 40 && pick(3) == 0)) {
        const int lo = pick(60);
        const Shape s{pick(2), pick(24), lo, lo + pick(12), pick(5), pick(4) == 0};
        linear->insert(s), interval->insert(s), live.push_back(s);
      } else if (pick(4) == 0) {
        const auto at = live.begin() + pick(static_cast<int>(live.size()));
        linear->erase(*at), interval->erase(*at), live.erase(at);
      }
      const int l = pick(2), t = pick(24), lo = pick(70), hi = lo + pick(6), owner = pick(6);
      const Hit want = linear->query(l, t, lo, hi, owner);
      hits += want != Hit::kClear;
      ASSERT_EQ(interval->query(l, t, lo, hi, owner), want) << "round " << round << " op " << op;
    }
    EXPECT_GT(hits, 50) << "the test should exercise conflicts";
  }
}
