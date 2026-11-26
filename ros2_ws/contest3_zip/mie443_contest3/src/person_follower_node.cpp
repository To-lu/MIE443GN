#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core.hpp>

namespace mie443_contest3
{

class PersonFollowerNode : public rclcpp::Node
{
public:
  PersonFollowerNode() : Node("person_follower_node")
  {
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/camera/depth/image_rect");
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/person_follower/cmd_vel");
    marker_topic_ = declare_parameter<std::string>("marker_topic", "person_follower/marker");
    min_y_ = declare_parameter<double>("min_y", 0.1);
    max_y_ = declare_parameter<double>("max_y", 0.5);
    min_x_ = declare_parameter<double>("min_x", -0.2);
    max_x_ = declare_parameter<double>("max_x", 0.2);
    max_z_ = declare_parameter<double>("max_z", 0.8);
    goal_z_ = declare_parameter<double>("goal_z", 0.6);
    z_scale_ = declare_parameter<double>("z_scale", 1.0);
    x_scale_ = declare_parameter<double>("x_scale", 5.0);
    min_points_ = declare_parameter<int>("min_points", 4000);
    max_linear_speed_ = declare_parameter<double>("max_linear_speed", 0.4);
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 1.2);
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_depth_optical_frame");
    enabled_ = declare_parameter<bool>("enabled", true);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, rclcpp::SystemDefaultsQoS());
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(marker_topic_, rclcpp::SystemDefaultsQoS());

    // Sensor QoS keeps up with the depth stream without back-pressure.
    auto qos = rclcpp::SensorDataQoS();
    image_sub_ = image_transport::create_subscription(
      this, depth_topic_, std::bind(&PersonFollowerNode::imageCallback, this, std::placeholders::_1),
      "raw", qos.get_rmw_qos_profile());

    toggle_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/set_enabled",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        enabled_ = request->data;
        response->success = true;
        response->message = enabled_ ? "Person follower enabled" : "Person follower disabled";
        RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
      });

    RCLCPP_INFO(get_logger(), "Person follower listening on %s", depth_topic_.c_str());
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    // Convert to a float image in meters.
    cv_bridge::CvImageConstPtr cv_ptr;
    double depth_scale = 1.0;
    try {
      if (msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
        cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::TYPE_16UC1);
        depth_scale = 0.001;  // millimeters to meters
      } else {
        cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::TYPE_32FC1);
        depth_scale = 1.0;
      }
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "cv_bridge exception: %s", e.what());
      return;
    }

    cv::Mat depth_meters;
    cv_ptr->image.convertTo(depth_meters, CV_32FC1, depth_scale);

    const auto width = msg->width;
    const auto height = msg->height;

    if (width == 0 || height == 0) {
      return;
    }

    // Precompute FOV-based projection similar to ROS 1 follower.
    const float x_radians_per_pixel = 60.0f / 57.0f / static_cast<float>(width);
    const float y_radians_per_pixel = 45.0f / 57.0f / static_cast<float>(width);
    std::vector<float> sin_pixel_x(width);
    for (size_t x = 0; x < width; ++x) {
      sin_pixel_x[x] = std::sin((static_cast<float>(x) - static_cast<float>(width) / 2.0f) *
                                x_radians_per_pixel);
    }
    std::vector<float> sin_pixel_y(height);
    for (size_t y = 0; y < height; ++y) {
      sin_pixel_y[y] = std::sin((static_cast<float>(height) / 2.0f - static_cast<float>(y)) *
                                y_radians_per_pixel);
    }

    float centroid_x = 0.0f;
    float centroid_y = 0.0f;
    float centroid_z = 1e6f;
    unsigned int n = 0;

    for (int v = 0; v < depth_meters.rows; ++v) {
      const float * depth_row = depth_meters.ptr<float>(v);
      for (int u = 0; u < depth_meters.cols; ++u) {
        const float depth_m = depth_row[u];
        if (!std::isfinite(depth_m) || depth_m <= 0.0f || depth_m > max_z_) {
          continue;
        }

        const float y_val = sin_pixel_y[v] * depth_m;
        const float x_val = sin_pixel_x[u] * depth_m;
        if (y_val > min_y_ && y_val < max_y_ && x_val > min_x_ && x_val < max_x_) {
          centroid_x += x_val;
          centroid_y += y_val;
          centroid_z = std::min(centroid_z, depth_m);
          ++n;
        }
      }
    }

    if (!enabled_) {
      publishMarkers(0.0, 0.0, 0.0);
      return;
    }

    if (n > static_cast<unsigned int>(min_points_)) {
      centroid_x /= static_cast<float>(n);
      centroid_y /= static_cast<float>(n);

      if (centroid_z > max_z_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "Centroid too far (%.2f m). Stopping.", centroid_z);
        cmd_pub_->publish(geometry_msgs::msg::Twist());
        publishMarkers(centroid_x, centroid_y, centroid_z);
        return;
      }

      publishMarkers(centroid_x, centroid_y, centroid_z);

      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = std::clamp((static_cast<double>(centroid_z) - goal_z_) * z_scale_,
                                -max_linear_speed_, max_linear_speed_);
      cmd.angular.z = std::clamp(-static_cast<double>(centroid_x) * x_scale_,
                                 -max_angular_speed_, max_angular_speed_);
      cmd_pub_->publish(cmd);
    } else {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000, "Not enough depth points detected (%u)", n);
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      publishMarkers(0.0, 0.0, 0.0);
    }
  }

  void publishMarkers(double x, double y, double z)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = now();
    marker.ns = "person_follower";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.2;
    marker.scale.y = 0.2;
    marker.scale.z = 0.2;
    marker.color.a = 1.0;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    marker_pub_->publish(marker);

    visualization_msgs::msg::Marker bbox;
    bbox.header.frame_id = frame_id_;
    bbox.header.stamp = now();
    bbox.ns = "person_follower";
    bbox.id = 1;
    bbox.type = visualization_msgs::msg::Marker::CUBE;
    bbox.action = visualization_msgs::msg::Marker::ADD;

    const double bbox_x = (min_x_ + max_x_) / 2.0;
    const double bbox_y = (min_y_ + max_y_) / 2.0;
    const double bbox_z = max_z_ / 2.0;
    bbox.pose.position.x = bbox_x;
    bbox.pose.position.y = -bbox_y;
    bbox.pose.position.z = bbox_z;
    bbox.pose.orientation.w = 1.0;
    bbox.scale.x = (max_x_ - bbox_x) * 2.0;
    bbox.scale.y = (max_y_ - bbox_y) * 2.0;
    bbox.scale.z = (max_z_ - bbox_z) * 2.0;
    bbox.color.a = 0.4;
    bbox.color.r = 0.0;
    bbox.color.g = 1.0;
    bbox.color.b = 0.0;
    marker_pub_->publish(bbox);
  }

  std::string depth_topic_;
  std::string cmd_vel_topic_;
  std::string marker_topic_;
  std::string frame_id_;
  double min_y_;
  double max_y_;
  double min_x_;
  double max_x_;
  double max_z_;
  double goal_z_;
  double z_scale_;
  double x_scale_;
  int min_points_;
  double max_linear_speed_;
  double max_angular_speed_;
  bool enabled_;

  image_transport::Subscriber image_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr toggle_srv_;
};

}  // namespace mie443_contest3

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mie443_contest3::PersonFollowerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
