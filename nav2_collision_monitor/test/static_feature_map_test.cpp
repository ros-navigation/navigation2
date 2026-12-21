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

#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>

#include "nav2_collision_monitor/static_feature_map.hpp"

using nav2_collision_monitor::StaticFeatureMap;

class FeatureFileTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto directory = std::filesystem::temp_directory_path() /
      ("nav2_features_" + std::to_string(std::random_device{}()));
    ASSERT_TRUE(std::filesystem::create_directory(directory));
    path = (directory / "geometry.yaml").string();
  }

  void TearDown() override
  {
    if (!path.empty()) {
      std::filesystem::remove(path);
      std::filesystem::remove(std::filesystem::path(path).parent_path());
    }
  }

  std::string path;
};

TEST_F(FeatureFileTest, roundTrip)
{
  StaticFeatureMap geometry;
  geometry.frame_id = "site/map";
  geometry.poles = {4.5, -0.72, 0.1};
  geometry.segments = {1.0, 1.5, -8.0, 1.5, -8.0, 1.5, 1.0, 0.0};
  std::ofstream(path) << geometry.toYaml();
  const auto loaded = StaticFeatureMap::load(path);
  EXPECT_EQ(loaded.frame_id, geometry.frame_id);
  EXPECT_EQ(loaded.poles, geometry.poles);
  EXPECT_EQ(loaded.segments, geometry.segments);

  geometry.poles.clear();
  std::ofstream(path) << geometry.toYaml();
  EXPECT_TRUE(StaticFeatureMap::load(path).poles.empty());
}

TEST_F(FeatureFileTest, rejectInvalidFixedFrameOnLoadAndSave)
{
  StaticFeatureMap geometry;
  geometry.poles = {4.0, 0.72, 0.1};
  for (const auto & frame : {"", "/map", "site map"}) {
    SCOPED_TRACE(frame);
    geometry.frame_id = frame;
    EXPECT_THROW(geometry.toYaml(), std::invalid_argument);
    std::ofstream(path) << "frame_id: '" << frame << "'\npoles: [4.0, 0.72, 0.1]\n";
    EXPECT_THROW(StaticFeatureMap::load(path), std::invalid_argument);
  }
}

TEST_F(FeatureFileTest, rejectInvalidGeometry)
{
  for (const auto & invalid : {
    "", "{}", "frame_id: map", "poles: [0, 0, 1]", "frame_id: map\npoles: [0, 1]",
    "frame_id: map\npoles: [0, 1, 0]", "frame_id: map\npoles: [0, 1, .nan]",
    "frame_id: map\nsegments: [1, 2, 1, 2]", "frame_id: map\nsegments: [1, 2, 3]",
    "frame_id: map\npoles: [1, 2, 3]\nframe_id: odom",
    "frame_id: map\nsegments: [1, 2, 3, 4]\nwrong_key: true",
    "frame_id: map\npoles: [1, 2, 3]\n---\nframe_id: odom",
    "frame_id: map\npoles: [[1, 2, 3]]"})
  {
    SCOPED_TRACE(invalid);
    std::ofstream(path) << invalid;
    EXPECT_THROW(StaticFeatureMap::load(path), std::exception);
  }
  StaticFeatureMap geometry;
  geometry.segments = {0.0, 1.0, std::numeric_limits<double>::infinity(), 0.0};
  EXPECT_THROW(geometry.toYaml(), std::exception);
}
