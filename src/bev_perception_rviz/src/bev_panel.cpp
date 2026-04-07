/**
 * @file bev_panel.cpp
 * @brief RViz2 Panel for BEV Perception Visualization
 */

#include "bev_perception_rviz/bev_panel.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QTimer>
#include <cmath>
#include <string>

#include <pluginlib/class_list_macros.hpp>
#include <bev_perception_fusion/msg/bev_perception_output.hpp>
#include <bev_perception_fusion/msg/bev_object.hpp>

namespace bev_perception_rviz
{

BevPanel::BevPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
}

void BevPanel::onInitialize()
{
  createUI();
  connectROS();
}

void BevPanel::createUI()
{
  auto layout = new QVBoxLayout(this);

  // Mode selection
  auto mode_group = new QGroupBox("Performance Mode");
  auto mode_layout = new QVBoxLayout();

  mode_property_ = new rviz_common::properties::EnumProperty(
    "Mode",
    "balanced",
    "Select performance mode",
    this
  );
  mode_property_->addOption("accuracy", 0);
  mode_property_->addOption("balanced", 1);
  mode_property_->addOption("speed", 2);

  connect(
    mode_property_, &rviz_common::properties::Property::changed,
    this, &BevPanel::onModeChanged
  );

  mode_layout->addWidget(mode_property_);
  mode_group->setLayout(mode_layout);
  layout->addWidget(mode_group);

  // Topic configuration
  auto topic_group = new QGroupBox("Topic Configuration");
  auto topic_layout = new QVBoxLayout();

  bev_topic_property_ = new rviz_common::properties::StringProperty(
    "BEV Topic",
    "/perception/object_recognition/output/bev_objects",
    "Topic for BEV perception output",
    this
  );
  connect(
    bev_topic_property_, &rviz_common::properties::Property::changed,
    this, &BevPanel::onTopicChanged
  );

  topic_layout->addWidget(bev_topic_property_);
  topic_group->setLayout(topic_layout);
  layout->addWidget(topic_group);

  // Refresh button
  refresh_button_ = new QPushButton("Refresh");
  connect(refresh_button_, &QPushButton::clicked, this, &BevPanel::onRefreshClicked);
  layout->addWidget(refresh_button_);

  // Detection table
  auto table_group = new QGroupBox("Detections");
  auto table_layout = new QVBoxLayout();

  detection_table_ = new QTableWidget();
  detection_table_->setColumnCount(4);
  detection_table_->setHorizontalHeaderLabels({"ID", "Type", "Confidence", "Distance"});

  auto header = detection_table_->horizontalHeader();
  header->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  header->setSectionResizeMode(1, QHeaderView::Stretch);
  header->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  header->setSectionResizeMode(3, QHeaderView::ResizeToContents);

  table_layout->addWidget(detection_table_);
  table_group->setLayout(table_layout);
  layout->addWidget(table_group, 1);

  // Status
  status_label_ = new QLabel("Status: Not connected");
  layout->addWidget(status_label_);
}

void BevPanel::connectROS()
{
  node_ = std::make_shared<rclcpp::Node>("bev_perception_rviz_panel");
  onTopicChanged();
  status_label_->setText("Status: Connected");
}

void BevPanel::onTopicChanged()
{
  // Re-subscribe to topic
  auto topic = bev_topic_property_->getString().toStdString();

  if (bev_sub_) {
    bev_sub_.reset();
  }

  auto callback = [this](const std::shared_ptr<bev_perception_fusion::msg::BevPerceptionOutput> msg) {
    onBevObjects(msg);
  };

  rclcpp::QoS qos_profile = rclcpp::SensorDataQoS();
  bev_sub_ = node_->create_subscription<bev_perception_fusion::msg::BevPerceptionOutput>(
    topic, qos_profile, callback);
}

void BevPanel::onBevObjects(const std::shared_ptr<bev_perception_fusion::msg::BevPerceptionOutput> msg)
{
  // Check if data has actually changed
  bool has_changes = false;

  if (!last_output_) {
    has_changes = true;
  } else {
    // Check if performance mode changed
    if (last_output_->performance_mode != msg->performance_mode) {
      has_changes = true;
    }
    // Check if detections changed
    else if (!detectionsEqual(current_detections_, msg->objects)) {
      has_changes = true;
    }
  }

  if (!has_changes) {
    return;
  }

  // Store reference to message and copy objects for display
  last_output_ = msg;
  current_detections_.clear();
  for (const auto & obj : msg->objects) {
    auto new_obj = std::make_shared<bev_perception_fusion::msg::BevObject>(obj);
    current_detections_.push_back(new_obj);
  }

  // Update UI in main thread
  QTimer::singleShot(0, this, &BevPanel::updateDetectionTable);
}

void BevPanel::updateDetectionTable()
{
  detection_table_->setRowCount(static_cast<int>(current_detections_.size()));

  for (size_t row = 0; row < current_detections_.size(); ++row) {
    const auto & det = current_detections_[row];

    auto id_item = new QTableWidgetItem(QString::number(det->id));
    detection_table_->setItem(static_cast<int>(row), 0, id_item);

    auto type_item = new QTableWidgetItem(QString::fromStdString(det->classification_label));
    detection_table_->setItem(static_cast<int>(row), 1, type_item);

    auto conf_item = new QTableWidgetItem(QString::number(det->confidence, 'f', 2));
    detection_table_->setItem(static_cast<int>(row), 2, conf_item);

    double distance = std::sqrt(det->x * det->x + det->y * det->y);
    auto dist_item = new QTableWidgetItem(QString::number(distance, 'f', 1) + "m");
    detection_table_->setItem(static_cast<int>(row), 3, dist_item);
  }

  std::string mode = last_output_ ? last_output_->performance_mode : "balanced";
  status_label_->setText(
    QString("Status: %1 mode | %2 detections")
    .arg(QString::fromStdString(mode))
    .arg(static_cast<int>(current_detections_.size()))
  );
}

bool BevPanel::detectionsEqual(
  const std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> & dets1,
  const std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> & dets2) const
{
  if (dets1.size() != dets2.size()) {
    return false;
  }

  for (size_t i = 0; i < dets1.size(); ++i) {
    const auto & d1 = dets1[i];
    const auto & d2 = dets2[i];
    if (d1->id != d2->id ||
        d1->confidence != d2->confidence ||
        d1->classification_label != d2->classification_label ||
        d1->x != d2->x ||
        d1->y != d2->y) {
      return false;
    }
  }
  return true;
}

bool BevPanel::detectionsEqual(
  const std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> & dets1,
  const std::vector<bev_perception_fusion::msg::BevObject> & dets2) const
{
  if (dets1.size() != dets2.size()) {
    return false;
  }

  for (size_t i = 0; i < dets1.size(); ++i) {
    const auto & d1 = dets1[i];
    const auto & d2 = dets2[i];
    if (d1->id != d2.id ||
        d1->confidence != d2.confidence ||
        d1->classification_label != d2.classification_label ||
        d1->x != d2.x ||
        d1->y != d2.y) {
      return false;
    }
  }
  return true;
}

void BevPanel::onModeChanged()
{
  // Mode property is only for UI display; actual mode comes from ROS messages
}

void BevPanel::onRefreshClicked()
{
  onTopicChanged();
}

void BevPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  mode_property_->load(config);
  bev_topic_property_->load(config);
}

void BevPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  mode_property_->save(config);
  bev_topic_property_->save(config);
}

}  // namespace bev_perception_rviz

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(bev_perception_rviz::BevPanel, rviz_common::Panel)
