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

#ifndef STATIC_FEATURE_PANEL_HPP_
#define STATIC_FEATURE_PANEL_HPP_

#include <optional>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_collision_monitor/static_feature_map.hpp"
#include "nav2_ros_common/publisher.hpp"
#include "nav2_ros_common/subscription.hpp"
#include "rviz_common/panel.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;

namespace nav2_rviz_plugins
{

/// Edit a separate survey layer in RViz using the Publish Point tool.
class StaticFeaturePanel : public rviz_common::Panel
{
public:
  explicit StaticFeaturePanel(QWidget * parent = nullptr);
  void onInitialize() override;

private:
  using Point = geometry_msgs::msg::Point;
  using Click = geometry_msgs::msg::PointStamped;
  using Markers = visualization_msgs::msg::MarkerArray;
  using FeatureMap = nav2_collision_monitor::StaticFeatureMap;
  enum Mode {View, Pole, Wall};

  /// Select the point tool and discard any unfinished wall on mode changes.
  void changeMode(int mode);
  /// Append one pole or collect a pair of wall endpoints in the same frame.
  void addPoint(const Click & msg);
  /// Correct the survey coordinates or radius of one row.
  void editSelected();
  void removeSelected();
  void openFile();
  void saveFile();
  /// Rebuild both the list and the retained marker preview from the same geometry.
  void refresh();

  QComboBox * mode_;
  QDoubleSpinBox * radius_;
  QListWidget * list_;
  QLabel * status_;
  QPushButton * save_;
  QPushButton * remove_;
  FeatureMap map_;
  std::optional<Point> start_;
  bool modified_{false};
  nav2::Subscription<Click>::SharedPtr clicks_;
  nav2::Publisher<Markers>::SharedPtr preview_;
};

}  // namespace nav2_rviz_plugins

#endif  // STATIC_FEATURE_PANEL_HPP_
