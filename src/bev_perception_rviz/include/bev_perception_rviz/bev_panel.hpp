#ifndef BEV_PERCEPTION_RVIZ_BEV_PANEL_HPP
#define BEV_PERCEPTION_RVIZ_BEV_PANEL_HPP

#include <rviz_common/panel.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/editable_combo_box_property.hpp>
#include <QPushButton>
#include <QTableWidget>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <memory>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>

// Forward declare messages
namespace bev_perception_fusion {
namespace msg {
class BevPerceptionOutput;
class BevObject;
}  // namespace msg
}  // namespace bev_perception_fusion

namespace bev_perception_rviz
{

class BevPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit BevPanel(QWidget * parent = nullptr);
  ~BevPanel() override = default;

  virtual void onInitialize() override;
  virtual void load(const rviz_common::Config & config) override;
  virtual void save(rviz_common::Config config) const override;

protected Q_SLOTS:
  void onModeChanged();
  void onTopicChanged();
  void onRefreshClicked();

private:
  void createUI();
  void connectROS();
  void updateDetectionTable();
  void onBevObjects(const std::shared_ptr<bev_perception_fusion::msg::BevPerceptionOutput> msg);
  bool detectionsEqual(const std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> & dets1,
                        const std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> & dets2) const;
  bool detectionsEqual(const std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> & dets1,
                        const std::vector<bev_perception_fusion::msg::BevObject> & dets2) const;

  // ROS 2 node
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std::shared_ptr<bev_perception_fusion::msg::BevPerceptionOutput>>::SharedPtr bev_sub_;

  // UI components
  rviz_common::properties::EditableComboBoxProperty * mode_property_;
  rviz_common::properties::StringProperty * bev_topic_property_;
  QPushButton * refresh_button_;
  QTableWidget * detection_table_;
  QLabel * status_label_;

  // Stored data
  std::shared_ptr<bev_perception_fusion::msg::BevPerceptionOutput const> last_output_;
  std::vector<std::shared_ptr<bev_perception_fusion::msg::BevObject>> current_detections_;
};

}  // namespace bev_perception_rviz

#endif  // BEV_PERCEPTION_RVIZ_BEV_PANEL_HPP
