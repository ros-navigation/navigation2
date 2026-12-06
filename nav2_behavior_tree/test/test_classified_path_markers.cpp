// Copyright (c) 2026 Origin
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
#include <cmath>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "nav2_behavior_tree/utils/classified_path_markers.hpp"

namespace nav2_behavior_tree::utils
{

using visualization_msgs::msg::Marker;

// Check that a color has the expected RGB components
static void expectRgb(const std_msgs::msg::ColorRGBA & color, float r, float g, float b)
{
  EXPECT_NEAR(color.r, r, 1e-6);
  EXPECT_NEAR(color.g, g, 1e-6);
  EXPECT_NEAR(color.b, b, 1e-6);
}

// Path in the map frame where pose i is at x = i
static nav_msgs::msg::Path makePath(size_t num_poses)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.poses.resize(num_poses);
  for (size_t i = 0; i < num_poses; ++i) {
    path.poses[i].pose.position.x = static_cast<double>(i);
    path.poses[i].pose.orientation.w = 1.0;
  }
  return path;
}

TEST(ClassifiedPathMarkersTest, ColorForClassUsesPaletteForFirstSixClasses)
{
  expectRgb(colorForClass(0), 0.2f, 0.4f, 1.0f);
  expectRgb(colorForClass(1), 0.2f, 0.8f, 0.2f);
  expectRgb(colorForClass(2), 0.9f, 0.1f, 0.1f);
  expectRgb(colorForClass(3), 1.0f, 0.6f, 0.0f);
  expectRgb(colorForClass(4), 0.8f, 0.2f, 0.8f);
  expectRgb(colorForClass(5), 0.2f, 0.8f, 0.8f);
  for (uint16_t c = 0; c < 6; ++c) {
    EXPECT_FLOAT_EQ(colorForClass(c).a, 1.0f);
  }
}

TEST(ClassifiedPathMarkersTest, ColorForClassIsDeterministicAndDistinct)
{
  std::vector<std_msgs::msg::ColorRGBA> colors;
  for (uint16_t c = 0; c < 100; ++c) {
    const auto color = colorForClass(c);
    expectRgb(colorForClass(c), color.r, color.g, color.b);
    colors.push_back(color);
  }
  for (size_t i = 0; i < colors.size(); ++i) {
    for (size_t j = i + 1; j < colors.size(); ++j) {
      const bool same = std::fabs(colors[i].r - colors[j].r) < 1e-6 &&
        std::fabs(colors[i].g - colors[j].g) < 1e-6 &&
        std::fabs(colors[i].b - colors[j].b) < 1e-6;
      EXPECT_FALSE(same) << "classes " << i << " and " << j << " share a color";
    }
  }
}

TEST(ClassifiedPathMarkersTest, ClassifiedPathMarkersOneColoredStrip)
{
  const std::vector<uint16_t> classes = {1, 1, 2, 2, 3};
  const auto path = makePath(classes.size());
  const auto markers = createClassifiedPathMarkers(path, classes, "custom_ns");

  ASSERT_EQ(markers.markers.size(), 2u);
  EXPECT_EQ(markers.markers[0].action, Marker::DELETEALL);
  EXPECT_EQ(markers.markers[0].ns, "custom_ns");

  const auto & strip = markers.markers[1];
  EXPECT_EQ(strip.header.frame_id, "map");
  EXPECT_EQ(strip.ns, "custom_ns");
  EXPECT_EQ(strip.id, 0);
  EXPECT_EQ(strip.type, Marker::LINE_STRIP);
  EXPECT_EQ(strip.action, Marker::ADD);
  EXPECT_DOUBLE_EQ(strip.scale.x, 0.05);
  ASSERT_EQ(strip.points.size(), classes.size());
  ASSERT_EQ(strip.colors.size(), classes.size());
  for (size_t i = 0; i < classes.size(); ++i) {
    EXPECT_DOUBLE_EQ(strip.points[i].x, path.poses[i].pose.position.x);
    const auto expected = colorForClass(classes[i]);
    expectRgb(strip.colors[i], expected.r, expected.g, expected.b);
    EXPECT_FLOAT_EQ(strip.colors[i].a, 0.9f);
  }
}

}  // namespace nav2_behavior_tree::utils

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
