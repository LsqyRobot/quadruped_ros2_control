// v0.0.3: unit tests for the bounded RL observation queue/history abstractions.
#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "rl_quadruped_controller/observation/ObservationHistory.h"
#include "rl_quadruped_controller/observation/ObservationQueue.h"
#include "rl_quadruped_controller/observation/ProprioceptiveObservation.h"

namespace
{
using rl_quadruped_controller::ObservationHistory;
using rl_quadruped_controller::ObservationQueue;
using rl_quadruped_controller::ProprioceptiveFrame;
using rl_quadruped_controller::ProprioceptiveObservation;

TEST(ObservationQueue, DefaultCapacityIsOneHundredFrames)
{
  ObservationQueue<int> queue;
  EXPECT_EQ(queue.capacity(), 100u);
  for (int i = 0; i < 150; ++i)
  {
    queue.push(i);
  }
  EXPECT_EQ(queue.size(), 100u);
  EXPECT_EQ(queue.dropped(), 50u);
  EXPECT_EQ(queue.pushed(), 150u);
  const auto snapshot = queue.snapshot();
  ASSERT_EQ(snapshot.size(), 100u);
  EXPECT_EQ(snapshot.front(), 50);
  EXPECT_EQ(snapshot.back(), 149);
}

TEST(ObservationQueue, LatestAndPopLatestAreLatestWins)
{
  ObservationQueue<int> queue(3);
  int value = -1;
  EXPECT_FALSE(queue.latest(value));
  EXPECT_FALSE(queue.popLatest(value));
  queue.push(1);
  queue.push(2);
  queue.push(3);
  queue.push(4);
  EXPECT_EQ(queue.dropped(), 1u);
  ASSERT_TRUE(queue.latest(value));
  EXPECT_EQ(value, 4);
  EXPECT_EQ(queue.size(), 3u);
  ASSERT_TRUE(queue.popLatest(value));
  EXPECT_EQ(value, 4);
  EXPECT_TRUE(queue.empty());
  EXPECT_TRUE(queue.snapshot().empty());
}

TEST(ObservationQueue, ClearResetsQueueAndCounters)
{
  ObservationQueue<int> queue(2);
  queue.push(1);
  queue.push(2);
  queue.push(3);
  queue.clear();
  EXPECT_TRUE(queue.empty());
  EXPECT_EQ(queue.pushed(), 0u);
  EXPECT_EQ(queue.dropped(), 0u);
  queue.push(9);
  int value = 0;
  ASSERT_TRUE(queue.latest(value));
  EXPECT_EQ(value, 9);
}

TEST(ProprioceptiveObservation, KeepsBoundedQueueAndMetadata)
{
  ProprioceptiveObservation observation(500.0, 100);
  EXPECT_EQ(observation.name(), "proprioception");
  EXPECT_DOUBLE_EQ(observation.rateHz(), 500.0);
  EXPECT_EQ(observation.queueCapacity(), 100u);
  EXPECT_EQ(observation.updateCount(), 0u);
  EXPECT_EQ(observation.droppedCount(), 0u);

  for (int i = 0; i < 105; ++i)
  {
    ProprioceptiveFrame frame;
    frame.sequence = static_cast<std::uint64_t>(i);
    frame.commands_xyz = {1.0f, 2.0f, 3.0f};
    observation.update(frame);
  }
  EXPECT_EQ(observation.size(), 100u);
  EXPECT_EQ(observation.updateCount(), 105u);
  EXPECT_EQ(observation.droppedCount(), 5u);

  ProprioceptiveFrame latest;
  ASSERT_TRUE(observation.latest(latest));
  EXPECT_EQ(latest.sequence, 104u);
  EXPECT_EQ(latest.commands_xyz[0], 1.0f);
  const auto all = observation.snapshot();
  ASSERT_EQ(all.size(), 100u);
  EXPECT_EQ(all.front().sequence, 5u);
  EXPECT_EQ(all.back().sequence, 104u);
  observation.reset();
  EXPECT_EQ(observation.size(), 0u);
  EXPECT_EQ(observation.updateCount(), 0u);
  EXPECT_EQ(observation.droppedCount(), 0u);
}

TEST(ObservationHistory, EmitsNewestToOldestLikeLegacyBuffer)
{
  ObservationHistory history(2, 3);
  auto all = history.get({2, 1, 0});
  ASSERT_EQ(all.size(), 6u);
  EXPECT_EQ(all, (std::vector<float>{0, 0, 0, 0, 0, 0}));

  history.insert({10, 11});
  all = history.get({2, 1, 0});
  EXPECT_EQ(all, (std::vector<float>{10, 11, 0, 0, 0, 0}));
  history.insert({20, 21});
  history.insert({30, 31});
  all = history.get({2, 1, 0});
  EXPECT_EQ(all, (std::vector<float>{30, 31, 20, 21, 10, 11}));
  EXPECT_EQ(history.get({0}), (std::vector<float>{30, 31}));

  history.clear();
  EXPECT_EQ(history.get({2, 1, 0}),
            (std::vector<float>{0, 0, 0, 0, 0, 0}));
  EXPECT_THROW(history.get({3}), std::out_of_range);
  EXPECT_THROW(history.insert({1}), std::invalid_argument);
}

TEST(ObservationHistory, TermMajorEmitsEachTermOldestToNewest)
{
  // Simulate getup actor layout: terms [A=2, B=1], history 4, ids oldest->newest.
  ObservationHistory history(3, 4);
  history.insert({10, 11, 100});
  history.insert({20, 21, 200});
  history.insert({30, 31, 300});
  history.insert({40, 41, 400});
  const auto out = history.getTermMajor({3, 2, 1, 0}, {0, 2}, {2, 1});
  EXPECT_EQ(out, (std::vector<float>{
    10, 11, 20, 21, 30, 31, 40, 41,
    100, 200, 300, 400,
  }));
  // 0 = newest: a plain newest-first term layout is also expressible.
  const auto newest = history.getTermMajor({0, 1, 2, 3}, {0, 2}, {2, 1});
  EXPECT_EQ(newest, (std::vector<float>{
    40, 41, 30, 31, 20, 21, 10, 11,
    400, 300, 200, 100,
  }));
  EXPECT_THROW(history.getTermMajor({4}, {0, 2}, {2, 1}), std::out_of_range);
  EXPECT_THROW(history.getTermMajor({0}, {2}, {2}), std::invalid_argument);
}

}  // namespace
