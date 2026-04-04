#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

class RadarPublisher : public rclcpp::Node
{
public:
    explicit RadarPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("radar_publisher", options)
    {
        // Declare parameters
        this->declare_parameter<std::string>("radar_id", "RADAR_FRONT");
        this->declare_parameter<std::string>("frame_id", "RADAR_FRONT");
        this->declare_parameter<std::string>("input_topic", "/carla/radar/front");
        this->declare_parameter<std::string>("output_topic", "/sensing/radar/front/raw");
        this->declare_parameter<double>("publish_rate", 10.0);

        // Get parameters
        radar_id_ = this->get_parameter("radar_id").as_string();
        frame_id_ = this->get_parameter("frame_id").as_string();
        input_topic_ = this->get_parameter("input_topic").as_string();
        output_topic_ = this->get_parameter("output_topic").as_string();
        publish_rate_ = this->get_parameter("publish_rate").as_double();

        // Create publisher
        rclcpp::QoS qos_profile = rclcpp::SensorDataQoS();
        pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            output_topic_, qos_profile);

        RCLCPP_INFO(
            this->get_logger(),
            "Radar publisher initialized for %s -> %s",
            input_topic_.c_str(), output_topic_.c_str());
    }

private:
    std::string radar_id_;
    std::string frame_id_;
    std::string input_topic_;
    std::string output_topic_;
    double publish_rate_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<RadarPublisher>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
