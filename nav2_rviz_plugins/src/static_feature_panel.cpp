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

#include "static_feature_panel.hpp"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QVBoxLayout>

#include <cmath>
#include <exception>
#include <utility>
#include <vector>

#include "nav2_ros_common/interface_factories.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/tool.hpp"
#include "rviz_common/tool_manager.hpp"

namespace nav2_rviz_plugins
{

StaticFeaturePanel::StaticFeaturePanel(QWidget * parent)
: Panel(parent)
{
  auto layout = new QVBoxLayout(this);
  auto fields = new QFormLayout();
  mode_ = new QComboBox();
  mode_->addItems({tr("View only"), tr("Pole"), tr("Wall")});
  fields->addRow(tr("Mark"), mode_);
  radius_ = new QDoubleSpinBox();
  radius_->setSuffix(tr(" m"));
  radius_->setDecimals(3);
  radius_->setRange(0.001, 100.0);
  radius_->setSingleStep(0.01);
  radius_->setValue(0.10);
  radius_->setEnabled(false);
  fields->addRow(tr("Pole radius"), radius_);
  layout->addLayout(fields);
  status_ = new QLabel(tr("Choose Pole or Wall to start marking the map."));
  status_->setTextFormat(Qt::PlainText);
  status_->setWordWrap(true);
  layout->addWidget(status_);
  list_ = new QListWidget();
  list_->setToolTip(tr("Double-click to correct coordinates or radius in metres."));
  layout->addWidget(list_);
  remove_ = new QPushButton(tr("Remove selected"));
  remove_->setEnabled(false);
  layout->addWidget(remove_);
  auto files = new QHBoxLayout();
  auto open = new QPushButton(tr("Open…"));
  save_ = new QPushButton(tr("Save as…"));
  save_->setEnabled(false);
  files->addWidget(open);
  files->addWidget(save_);
  layout->addLayout(files);
  connect(mode_, qOverload<int>(&QComboBox::currentIndexChanged),
    this, &StaticFeaturePanel::changeMode);
  connect(list_, &QListWidget::itemDoubleClicked, this, &StaticFeaturePanel::editSelected);
  connect(list_, &QListWidget::currentRowChanged, this, [this](int row) {
      remove_->setEnabled(row >= 0);
    });
  connect(remove_, &QPushButton::clicked, this, &StaticFeaturePanel::removeSelected);
  connect(open, &QPushButton::clicked, this, &StaticFeaturePanel::openFile);
  connect(save_, &QPushButton::clicked, this, &StaticFeaturePanel::saveFile);
}

void StaticFeaturePanel::onInitialize()
{
  const auto ros = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!ros) {
    setEnabled(false);
    return;
  }
  const auto node = ros->get_raw_node();
  preview_ = nav2::interfaces::create_publisher<Markers>(
    node, "static_feature_preview", rclcpp::QoS(1).transient_local());
  // RViz owns a regular ROS node, so the panel activates its own preview.
  preview_->on_activate();
  clicks_ = nav2::interfaces::create_subscription<Click>(
    node, "clicked_point", [this](Click::ConstSharedPtr msg) {
      QMetaObject::invokeMethod(
        this, [this, msg]() {addPoint(*msg);}, Qt::QueuedConnection);
    });
}

void StaticFeaturePanel::changeMode(int mode)
{
  start_.reset();
  radius_->setEnabled(mode == Pole);
  refresh();
  auto tools = getDisplayContext()->getToolManager();
  if (mode == View) {
    tools->setCurrentTool(tools->getDefaultTool());
    status_->setText(tr("Double-click a row to edit its measurements."));
    return;
  }
  for (int i = 0; i < tools->numTools(); ++i) {
    auto tool = tools->getTool(i);
    if (tool->getClassId() == "rviz_default_plugins/PublishPoint") {
      tools->setCurrentTool(tool);
      status_->setText(mode == Pole ? tr("Click the centre of each pole.") :
        tr("Click the first wall endpoint."));
      return;
    }
  }
  status_->setText(tr("Add the Publish Point tool to RViz and select it."));
}

void StaticFeaturePanel::addPoint(const Click & msg)
{
  if (!isVisible() || mode_->currentIndex() == View) {
    return;
  }
  const auto & frame = msg.header.frame_id;
  const auto & p = msg.point;
  if (frame.empty() || frame != getDisplayContext()->getFixedFrame().toStdString() ||
    !std::isfinite(p.x) || !std::isfinite(p.y))
  {
    status_->setText(tr("Expected a finite point in the RViz fixed frame."));
    return;
  }
  if (!start_ && map_.poles.empty() && map_.segments.empty()) {
    map_.frame_id = frame;
  }
  if (frame != map_.frame_id) {
    const auto frame_name = QString::fromStdString(map_.frame_id);
    status_->setText(tr("Set the RViz fixed frame to %1.").arg(frame_name));
    return;
  }
  if (mode_->currentIndex() == Pole) {
    map_.poles.insert(map_.poles.end(), {p.x, p.y, radius_->value()});
    status_->setText(tr("Pole added. Double-click a row to edit it."));
  } else if (!start_) {
    start_ = p;
    status_->setText(tr("Click the other endpoint. Switch to View only to cancel."));
    refresh();
    return;
  } else if (p.x == start_->x && p.y == start_->y) {
    status_->setText(tr("Choose a different endpoint."));
    return;
  } else {
    map_.segments.insert(map_.segments.end(), {start_->x, start_->y, p.x, p.y});
    start_.reset();
    status_->setText(tr("Wall added. Click to begin another wall."));
  }
  modified_ = true;
  refresh();
}

void StaticFeaturePanel::removeSelected()
{
  const int row = list_->currentRow();
  if (row < 0) {
    return;
  }
  const int count = static_cast<int>(map_.poles.size() / 3);
  if (row < count) {
    auto first = map_.poles.begin() + 3 * row;
    map_.poles.erase(first, first + 3);
  } else {
    auto first = map_.segments.begin() + 4 * (row - count);
    map_.segments.erase(first, first + 4);
  }
  modified_ = true;
  refresh();
}

void StaticFeaturePanel::editSelected()
{
  const int row = list_->currentRow();
  if (row < 0) {
    return;
  }
  auto updated = map_;
  const int count = static_cast<int>(updated.poles.size() / 3);
  const bool pole = row < count;
  const int size = pole ? 3 : 4;
  auto first = pole ? updated.poles.begin() + 3 * row :
    updated.segments.begin() + 4 * (row - count);
  QStringList values;
  for (int i = 0; i < size; ++i) {
    values << QString::number(first[i], 'g', 15);
  }
  bool ok;
  const auto text = QInputDialog::getText(
    this, tr("Edit feature"), pole ? tr("x, y, radius (m)") : tr("x1, y1, x2, y2 (m)"),
    QLineEdit::Normal, values.join(", "), &ok);
  if (!ok) {
    return;
  }
  values = text.split(',');
  ok = values.size() == size;
  for (int i = 0; ok && i < size; ++i) {
    first[i] = values[i].toDouble(&ok);
  }
  if (!ok) {
    status_->setText(tr("Enter %1 comma-separated numbers.").arg(size));
    return;
  }
  try {
    updated.validate();
    map_ = std::move(updated);
    modified_ = true;
    refresh();
  } catch (const std::exception & error) {
    status_->setText(QString::fromUtf8(error.what()));
  }
}

void StaticFeaturePanel::openFile()
{
  if ((modified_ || start_) && QMessageBox::question(
      this, tr("Open features"), tr("Discard unsaved edits?"),
      QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
  {
    return;
  }
  const auto path = QFileDialog::getOpenFileName(
    this, tr("Open features"), "", tr("YAML (*.yaml *.yml)"));
  if (path.isEmpty()) {
    return;
  }
  try {
    auto loaded = FeatureMap::load(path.toStdString());
    if (loaded.frame_id != getDisplayContext()->getFixedFrame().toStdString()) {
      status_->setText(tr("Set the RViz fixed frame to %1 before opening.").arg(
          QString::fromStdString(loaded.frame_id)));
      return;
    }
    map_ = std::move(loaded);
    start_.reset();
    modified_ = false;
    mode_->setCurrentIndex(View);
    refresh();
    status_->setText(tr("Opened %1").arg(path));
  } catch (const std::exception & error) {
    status_->setText(QString::fromUtf8(error.what()));
  }
}

void StaticFeaturePanel::saveFile()
{
  const auto path = QFileDialog::getSaveFileName(
    this, tr("Save features"), "static_features.yaml", tr("YAML (*.yaml *.yml)"));
  if (path.isEmpty()) {
    return;
  }
  try {
    const auto yaml = QByteArray::fromStdString(map_.toYaml());
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(yaml) != yaml.size() || !file.commit()) {
      status_->setText(file.errorString());
      return;
    }
    modified_ = false;
    status_->setText(tr("Saved %1").arg(path));
  } catch (const std::exception & error) {
    status_->setText(QString::fromUtf8(error.what()));
  }
}

void StaticFeaturePanel::refresh()
{
  using Marker = visualization_msgs::msg::Marker;
  list_->clear();
  save_->setEnabled(!start_ && (!map_.poles.empty() || !map_.segments.empty()));
  Markers markers;
  Marker marker;
  marker.header.frame_id = map_.frame_id;
  marker.ns = "static_features";
  marker.action = Marker::DELETEALL;
  markers.markers.push_back(marker);
  marker.action = Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.pose.position.z = 0.04;
  marker.color.a = 0.9;
  marker.color.r = 1.0;
  marker.color.g = 0.65;
  marker.scale.z = 0.07;
  marker.type = Marker::CYLINDER;
  const auto & poles = map_.poles;
  for (size_t i = 0; i < poles.size(); i += 3) {
    list_->addItem(tr("Pole   (%1, %2)   r %3").arg(poles[i]).arg(poles[i + 1]).arg(poles[i + 2]));
    marker.pose.position.x = poles[i];
    marker.pose.position.y = poles[i + 1];
    marker.scale.x = marker.scale.y = 2 * poles[i + 2];
    marker.id++;
    markers.markers.push_back(marker);
  }

  if (start_) {
    marker.pose.position.x = start_->x;
    marker.pose.position.y = start_->y;
    marker.scale.x = marker.scale.y = 0.12;
    marker.id++;
    markers.markers.push_back(marker);
  }
  const auto & walls = map_.segments;
  marker.type = Marker::LINE_LIST;
  marker.pose.position.x = marker.pose.position.y = 0.0;
  marker.scale.x = 0.045;
  marker.color.r = 0.0;
  marker.color.g = 0.8;
  marker.color.b = 1.0;
  for (size_t i = 0; i < walls.size(); i += 4) {
    list_->addItem(tr("Wall   (%1, %2) → (%3, %4)").arg(walls[i]).arg(walls[i + 1]).arg(
        walls[i + 2]).arg(walls[i + 3]));
    Point point;
    point.x = walls[i];
    point.y = walls[i + 1];
    marker.points.push_back(point);
    point.x = walls[i + 2];
    point.y = walls[i + 3];
    marker.points.push_back(point);
  }
  if (!marker.points.empty()) {
    marker.id++;
    markers.markers.push_back(marker);
  }
  preview_->publish(markers);
}

}  // namespace nav2_rviz_plugins

PLUGINLIB_EXPORT_CLASS(nav2_rviz_plugins::StaticFeaturePanel, rviz_common::Panel)
