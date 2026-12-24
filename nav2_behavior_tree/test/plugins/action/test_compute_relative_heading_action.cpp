// Copyright (c) 2026 Hello Robot Inc. (Ola Ghattas)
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
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_behavior_tree/plugins/action/compute_relative_heading_action.hpp"

class ComputeRelativeHeadingTestFixture : public ::testing::Test
{
public:
  void SetUp() override
  {
    factory_.registerNodeType<nav2_behavior_tree::ComputeRelativeHeading>(
      "ComputeRelativeHeading");
    blackboard_ = BT::Blackboard::create();
    const std::string xml_txt =
      R"(
        <root BTCPP_format="4">
          <BehaviorTree ID="MainTree">
            <ComputeRelativeHeading current_pose="{current_pose}"
                                    target_heading="{target_heading}"
                                    spin_dist="{spin_dist}"/>
          </BehaviorTree>
        </root>)";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml_txt, blackboard_));
  }

protected:
  double spinDist(double robot_yaw, double target_heading)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, robot_yaw);
    pose.pose.orientation = tf2::toMsg(q);
    blackboard_->set("current_pose", pose);
    blackboard_->set("target_heading", target_heading);
    EXPECT_EQ(tree_->rootNode()->executeTick(), BT::NodeStatus::SUCCESS);
    return blackboard_->get<double>("spin_dist");
  }

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  std::unique_ptr<BT::Tree> tree_;
};

TEST_F(ComputeRelativeHeadingTestFixture, test_simple_turns)
{
  EXPECT_NEAR(spinDist(0.0, 0.0), 0.0, 1e-6);
  EXPECT_NEAR(spinDist(0.0, M_PI_2), M_PI_2, 1e-6);
  EXPECT_NEAR(spinDist(0.0, -M_PI_2), -M_PI_2, 1e-6);
  EXPECT_NEAR(spinDist(M_PI_2, 0.0), -M_PI_2, 1e-6);
}

TEST_F(ComputeRelativeHeadingTestFixture, test_turns_the_short_way)
{
  // Across +/-pi
  const double deg = M_PI / 180.0;
  EXPECT_NEAR(spinDist(170.0 * deg, -170.0 * deg), 20.0 * deg, 1e-6);
  EXPECT_NEAR(spinDist(-170.0 * deg, 170.0 * deg), -20.0 * deg, 1e-6);
  // Target given outside [-pi, pi]
  EXPECT_NEAR(spinDist(0.0, 2.0 * M_PI + 0.1), 0.1, 1e-6);
}

TEST_F(ComputeRelativeHeadingTestFixture, test_missing_input_fails)
{
  EXPECT_EQ(tree_->rootNode()->executeTick(), BT::NodeStatus::FAILURE);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int all_successful = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return all_successful;
}
