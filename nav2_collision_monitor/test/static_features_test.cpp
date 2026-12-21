// Copyright 2026 Navigation2 Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <limits>

#include "nav2_collision_monitor/pole_tracker.hpp"
#include "nav2_collision_monitor/static_features.hpp"
#include "nav2_collision_monitor/static_slowdown.hpp"
#include "nav2_collision_monitor/types.hpp"

using nav2_collision_monitor::Action;
using nav2_collision_monitor::Point;
using nav2_collision_monitor::PoleTracker;
using nav2_collision_monitor::StaticFeatures;
using nav2_collision_monitor::StaticObstaclePolicy;
using nav2_collision_monitor::StaticRecovery;
using nav2_collision_monitor::StopZoneResponse;
using nav2_collision_monitor::Velocity;
using nav2_collision_monitor::APPROACH;
using nav2_collision_monitor::DO_NOTHING;
using nav2_collision_monitor::LIMIT;
using nav2_collision_monitor::SLOWDOWN;
using nav2_collision_monitor::STOP;

TEST(StaticFeatures, DistanceFromBase)
{
  Point point{0.3, -0.4, 1.0, "scan"};
  EXPECT_TRUE(point.keepForCollision(0.25));
  point.confirmed_static = true;
  EXPECT_TRUE(point.keepForCollision(0.0));
  EXPECT_TRUE(point.keepForCollision(0.5));
  EXPECT_FALSE(point.keepForCollision(0.49));
}

TEST(StaticFeatures, RejectInvalidConfiguration)
{
  StaticFeatures tracker;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tracker.configure({1, 2, 3}, 0.02, 1, 0.2));
  EXPECT_FALSE(tracker.configure({1, 2, 1, 2}, 0.02, 1, 0.2));
  EXPECT_FALSE(tracker.configure({1, 2, 3, nan}, 0.02, 1, 0.2));
  EXPECT_FALSE(tracker.configure({1, 2, 3, 4}, 0, 1, 0.2));
  EXPECT_FALSE(tracker.configure({1, 2, 3, 4}, 0.02, nan, 0.2));
  EXPECT_FALSE(tracker.configure({1, 2, 3, 4}, 0.02, 1, -1));
}

TEST(StaticFeatures, IndependentReturnsAndRepeatedCommands)
{
  StaticFeatures tracker;
  ASSERT_TRUE(tracker.configure({1, 0, 1, 2, 0, 3, 2, 3}, 0.02, 0.2, 0.15));
  const int64_t step = 100000000;
  for (int i : {1, 1, 2, 3, 3}) {
    ASSERT_TRUE(tracker.beginScan(step * i, step * i));
    EXPECT_EQ(tracker.observe(1.0, 0.51), i == 3);
    EXPECT_EQ(tracker.observe(0.51, 3.0), i == 3);
    EXPECT_FALSE(tracker.observe(0.94, 0.51));  // Foreground in front of the wall
    EXPECT_FALSE(tracker.observe(1.0, 0.71 + i * 0.04));  // Moving along it
    EXPECT_FALSE(tracker.observe(1.0, 2.01));  // Beyond the endpoint
  }
  ASSERT_TRUE(tracker.beginScan(step * 4, step * 4));
  EXPECT_FALSE(tracker.observe(1.0, 0.81));
  ASSERT_TRUE(tracker.beginScan(step * 5, step * 5));
  EXPECT_FALSE(tracker.observe(1.0, 0.51));  // Previously occluded
}

TEST(StaticFeatures, DriftAndHistoryLoss)
{
  StaticFeatures tracker;
  ASSERT_TRUE(tracker.configure({0, 0, 2, 0}, 0.02, 0.1, 0.15));
  const int64_t step = 100000000;
  auto observe = [&](int i, double y) {
      EXPECT_TRUE(tracker.beginScan(i * step, i * step));
      return tracker.observe(0.41, y);
    };
  EXPECT_FALSE(observe(1, -0.015));
  EXPECT_TRUE(observe(2, 0.0));
  EXPECT_FALSE(observe(3, 0.015));
  EXPECT_FALSE(observe(5, 0.015));
  EXPECT_TRUE(observe(6, 0.015));
  EXPECT_FALSE(observe(4, 0.015));
  tracker.reset();
  EXPECT_FALSE(observe(5, 0.015));
  EXPECT_FALSE(tracker.beginScan(5 * step, 7 * step));
  EXPECT_FALSE(tracker.beginScan(7 * step, 6 * step));
  EXPECT_FALSE(tracker.beginScan(0, 0));
  EXPECT_FALSE(tracker.observe(0.41, 0.0));
}

TEST(PoleTracker, AcquireFromDistanceAndConfirmOnlyVisibleSurface)
{
  PoleTracker tracker;
  ASSERT_TRUE(tracker.configure({4, 0, 0.1}, 0.02, 0.2, 0.25, 3.0, 3));
  const int64_t step = 100000000;
  for (int i = 1; i <= 4; ++i) {
    tracker.beginScan(i * step, 2, 0);
    EXPECT_EQ(tracker.observe(3.9, 0), 0);
  }
  tracker.beginScan(5 * step, 0, 0);
  EXPECT_EQ(tracker.observe(3.9, 0), 0);
  for (int i = 0; i < 5; ++i) {
    tracker.beginScan(7 * step, 1.2, 0);
    EXPECT_NEAR(tracker.observe(3.9, 0), 2.0 / 3, 1e-9);
    EXPECT_NEAR(tracker.observe(3.9, 0.01), 2.0 / 3, 1e-9);
  }
  tracker.beginScan(8 * step, 2.5, 0);
  EXPECT_EQ(tracker.observe(3.9, 0), 1);
  EXPECT_EQ(tracker.observe(3.8, 0), 0);
  EXPECT_EQ(tracker.observe(4.1, 0), 0);
  tracker.beginScan(9 * step, 2.6, 0);
  tracker.beginScan(10 * step, 2.7, 0);
  EXPECT_EQ(tracker.observe(3.9, 0), 0);
}

TEST(PoleTracker, RejectInvalidPolesAndResetAfterGap)
{
  PoleTracker tracker;
  EXPECT_FALSE(tracker.configure({4, 0}, 0.02, 0.1, 0.25, 3, 2));
  EXPECT_FALSE(tracker.configure({4, 0, 0.01}, 0.02, 0.1, 0.25, 3, 2));
  EXPECT_FALSE(tracker.configure({4, 0, 0.1}, 0.02, 0.1, 0.25, 3, 1));
  ASSERT_TRUE(tracker.configure({4, 0, 0.1}, 0.02, 0.1, 0.25, 3, 2));
  for (int i : {1, 2, 5, 6, 1}) {
    tracker.beginScan(i * 100000000LL, 0, 0);
    EXPECT_EQ(tracker.observe(3.9, 0), i == 2 || i == 6 ? 1 : 0);
  }
  tracker.beginScan(200000000LL, 0, 0);
  ASSERT_EQ(tracker.observe(3.9, 0), 1.0);
  tracker.beginScan(0, 0, 0);
  EXPECT_EQ(tracker.observe(3.9, 0), 0.0);
  EXPECT_EQ(tracker.confidence(0), 0.0);
}

TEST(StaticSlowdown, ConfigurationAndBoundaries)
{
  StaticObstaclePolicy policy;
  EXPECT_TRUE(policy.valid(STOP));
  EXPECT_EQ(policy.speedRatio(0.6), 1.0);
  policy.slowdown_distance = 1.75;
  EXPECT_FALSE(policy.valid(STOP));
  policy.keep_distance = 0.55;
  ASSERT_TRUE(policy.valid(STOP));
  EXPECT_FALSE(policy.valid(APPROACH));
  EXPECT_FALSE(policy.valid(LIMIT));
  EXPECT_FALSE(policy.valid(SLOWDOWN));
  EXPECT_EQ(policy.speedRatio(2.0), 1.0);
  EXPECT_EQ(policy.speedRatio(1.75), 1.0);
  EXPECT_NEAR(policy.speedRatio(1.15), 0.6, 1e-12);
  EXPECT_EQ(policy.speedRatio(0.55), 0.2);
  EXPECT_EQ(policy.speedRatio(0.4), 0.2);
  for (double invalid : {-0.1, 0.55, 0.2, std::numeric_limits<double>::infinity()}) {
    policy.slowdown_distance = invalid;
    EXPECT_FALSE(policy.valid(STOP));
  }
  policy.slowdown_distance = 1.75;
  for (double invalid : {0.0, 1.0, -0.2, std::numeric_limits<double>::quiet_NaN()}) {
    policy.min_speed_ratio = invalid;
    EXPECT_FALSE(policy.valid(STOP));
  }
}

TEST(StaticSlowdown, NearestReturnControlsAllComponents)
{
  const StaticObstaclePolicy policy{0.5, 1.5, 0.2};
  const Velocity cmd{-0.5, 0.25, -0.2};
  Action result{DO_NOTHING, cmd, "", {}};
  StopZoneResponse zone;
  zone.observe({0.1, 0.0, 0.0, "dynamic"});
  EXPECT_FALSE(zone.apply(policy, "Stop", cmd, false, {}, result));
  zone.observe({0.6, -0.8, 1.0, "nearest", true});
  zone.observe({-1.25, 0.0, 0.0, "farther", true});
  ASSERT_TRUE(zone.apply(policy, "Stop", cmd, false, {}, result));
  EXPECT_EQ(result.action_type, SLOWDOWN);
  EXPECT_NEAR(result.req_vel.x, -0.3, 1e-12);
  EXPECT_NEAR(result.req_vel.y, 0.15, 1e-12);
  EXPECT_NEAR(result.req_vel.tw, -0.12, 1e-12);
  ASSERT_EQ(result.triggering_points.size(), 1u);
  EXPECT_EQ(result.triggering_points.front().source, "nearest");
  EXPECT_FALSE(zone.apply(policy, "Second", cmd, false, {}, result));
  EXPECT_EQ(result.polygon_name, "Stop");
  EXPECT_FALSE(StopZoneResponse{}.apply(policy, "Stop", cmd, false, {}, result));
}

TEST(StaticSlowdown, MoreRestrictiveLimitsAndStopsWin)
{
  const StaticObstaclePolicy policy{0.5, 1.5, 0.2};
  const Velocity cmd{1.0, 0, 0};
  StopZoneResponse zone;
  zone.observe({1.0, 0, 0, "pole", true});
  Action result{LIMIT, cmd * 0.25, "limit", {}};
  EXPECT_FALSE(zone.apply(policy, "Stop", cmd, false, {}, result));
  EXPECT_EQ(result.req_vel.x, 0.25);
  ASSERT_TRUE(zone.apply(policy, "Stop", cmd, true, {{0.9, 0, 0, "moving"}}, result));
  EXPECT_EQ(result.action_type, STOP);
  EXPECT_TRUE(result.req_vel.isZero());
  ASSERT_EQ(result.triggering_points.size(), 1u);
  EXPECT_EQ(result.triggering_points[0].source, "moving");
  EXPECT_FALSE(zone.apply(policy, "Other", cmd, false, {}, result));
  EXPECT_TRUE(result.req_vel.isZero());
  // Release debounce may keep a stop active even with no remaining stop points.
  result = {DO_NOTHING, cmd, "", {}};
  ASSERT_TRUE(zone.apply(policy, "Stop", cmd, true, {}, result));
  EXPECT_TRUE(result.req_vel.isZero());
  EXPECT_TRUE(result.triggering_points.empty());
}

TEST(StaticSlowdown, EveryCentimeterAndDisabledMode)
{
  const StaticObstaclePolicy policy{0.55, 1.75, 0.2};
  const Velocity command{0.5, 0, 0};
  double last = 1.0;
  for (int cm = 175; cm >= 55; --cm) {
    const double d = cm / 100.0;
    const Point hit{d, 0, 0, "scan", true};
    StopZoneResponse zone;
    zone.observe(hit);
    Action result{DO_NOTHING, command, "", {}};
    EXPECT_FALSE(zone.apply({0.55, 0, 0.2}, "Stop", command, false, {}, result));
    zone.apply(policy, "Stop", command, hit.keepForCollision(policy.keep_distance), {}, result);
    EXPECT_LT(result.req_vel.x, last);
    EXPECT_NEAR(result.req_vel.x, cm == 55 ? 0 : (cm - 25) / 300.0, 1e-12);
    last = result.req_vel.x;
  }
}

TEST(StaticRecovery, LinearAndAngularLimitsPreserveCurvature)
{
  StaticRecovery recovery;
  EXPECT_FALSE(recovery.configure(0, 1));
  EXPECT_FALSE(recovery.configure(0.5, std::numeric_limits<double>::infinity()));
  ASSERT_TRUE(recovery.configure(0.5, 0.2));
  const Velocity cmd{0.3, -0.4, 0.5};
  Action a{SLOWDOWN, cmd * 0.2, "pole", {}};
  EXPECT_FALSE(recovery.apply(0, cmd, true, a));
  a = {DO_NOTHING, cmd, "", {}};
  ASSERT_TRUE(recovery.apply(50000000, cmd, false, a));
  EXPECT_EQ(a.action_type, SLOWDOWN);
  EXPECT_EQ(a.polygon_name, "pole");
  EXPECT_NEAR(a.req_vel.x, 0.066, 1e-12);
  EXPECT_NEAR(a.req_vel.y, -0.088, 1e-12);
  EXPECT_NEAR(a.req_vel.tw, 0.11, 1e-12);
  EXPECT_NEAR(a.slowdown_ratio, 0.22, 1e-12);
  recovery.reset();
  a = {DO_NOTHING, cmd, "", {}};
  EXPECT_FALSE(recovery.apply(60000000, cmd, false, a));
  EXPECT_EQ(a.req_vel.x, cmd.x);
}

TEST(StaticRecovery, NeverDelaysStopOrLowerCommands)
{
  StaticRecovery recovery;
  const Velocity cmd{0.5, 0, 0};
  Action a{SLOWDOWN, cmd * 0.5, "pole", {}};
  recovery.apply(0, cmd, true, a);
  a = {LIMIT, cmd * 0.1, "limit", {}};
  EXPECT_FALSE(recovery.apply(40000000, cmd, false, a));
  EXPECT_EQ(a.action_type, LIMIT);
  EXPECT_DOUBLE_EQ(a.req_vel.x, 0.05);
  a = {STOP, {}, "stop", {}};
  EXPECT_FALSE(recovery.apply(80000000, cmd, false, a));
  EXPECT_TRUE(a.req_vel.isZero());
  EXPECT_EQ(a.action_type, STOP);
  a = {DO_NOTHING, cmd, "", {}};
  EXPECT_TRUE(recovery.apply(120000000, cmd, false, a));
  EXPECT_DOUBLE_EQ(a.req_vel.x, 0.02);
  a = {DO_NOTHING, cmd, "", {}};
  EXPECT_TRUE(recovery.apply(40000000, cmd, false, a));
  EXPECT_DOUBLE_EQ(a.req_vel.x, 0.02);
  a = {DO_NOTHING, cmd, "", {}};
  EXPECT_TRUE(recovery.apply(5000000000LL, cmd, false, a));
  EXPECT_NEAR(a.req_vel.x, 0.07, 1e-12);
}

TEST(StaticRecovery, RotationAndCompletion)
{
  StaticRecovery recovery;
  const Velocity cmd{0, 0, -0.3};
  Action a{SLOWDOWN, cmd * 0.5, "pole", {}};
  recovery.apply(0, cmd, true, a);
  for (int i = 1; i <= 4; ++i) {
    a = {DO_NOTHING, cmd, "", {}};
    recovery.apply(i * 50000000LL, cmd, false, a);
    EXPECT_NEAR(a.req_vel.tw, -std::min(0.3, 0.15 + 0.05 * i), 1e-12);
  }
  EXPECT_EQ(a.action_type, DO_NOTHING);
  a = {DO_NOTHING, {0.8, 0, 0}, "", {}};
  EXPECT_FALSE(recovery.apply(250000000, a.req_vel, false, a));
  EXPECT_DOUBLE_EQ(a.req_vel.x, 0.8);
}
