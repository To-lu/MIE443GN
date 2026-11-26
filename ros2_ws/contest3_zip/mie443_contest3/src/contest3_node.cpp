#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <irobot_create_msgs/msg/hazard_detection.hpp>
#include <irobot_create_msgs/msg/hazard_detection_vector.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

using namespace std::chrono_literals;

class Contest3Node : public rclcpp::Node
{
public:
  Contest3Node() : Node("contest3_node")
  {
    follow_cmd_topic_ = declare_parameter<std::string>(
      "follow_cmd_topic", "/person_follower/cmd_vel");
    cmd_vel_topic_ = declare_parameter<std::string>(
      "cmd_vel_topic", "/cmd_vel");
    hazard_topic_ = declare_parameter<std::string>(
      "hazard_topic", "/hazard_detection");

    max_run_time_sec_ = declare_parameter<double>("max_run_time_sec", 480.0);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 10.0);
    hazard_timeout_sec_ = declare_parameter<double>("hazard_timeout_sec", 1.5);
    cmd_frame_id_ = declare_parameter<std::string>("cmd_frame_id", "base_link");

    follow_enabled_ = true;
    hazard_active_ = false;
    got_follow_cmd_ = false;
    start_time_ = now();

    world_state_ = static_cast<int>(WorldState::IDLE);

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      cmd_vel_topic_, rclcpp::SystemDefaultsQoS());

    auto sensor_qos = rclcpp::SensorDataQoS();

    follower_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      follow_cmd_topic_, sensor_qos,
      [this](const geometry_msgs::msg::Twist & msg)
      {
        last_follow_cmd_ = msg;
        got_follow_cmd_ = true;
      });

    hazard_sub_ = create_subscription<irobot_create_msgs::msg::HazardDetectionVector>(
      hazard_topic_, 10,
      std::bind(&Contest3Node::hazardCallback, this, std::placeholders::_1));

    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/set_follow_enabled",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response)
      {
        follow_enabled_ = request->data;
        response->success = true;
        response->message =
          follow_enabled_ ? "Follower enabled" : "Follower disabled";
      });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate_hz_),
      std::bind(&Contest3Node::onTimer, this));
  }

private:
  enum class WorldState
  {
    IDLE = 0,
    FOLLOW = 1,
    HAZARD_STOP = 2,
    DONE = 3
  };

  void hazardCallback(
    const irobot_create_msgs::msg::HazardDetectionVector & msg)
  {
    for (const auto & detection : msg.detections) {
      hazard_active_ = true;
      hazard_clear_time_ =
        now() + rclcpp::Duration::from_seconds(hazard_timeout_sec_);
      return;
    }
  }

  void publishStamped(
    const geometry_msgs::msg::Twist & cmd,
    const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TwistStamped stamped;
    stamped.header.stamp = stamp;
    stamped.header.frame_id = cmd_frame_id_;
    stamped.twist = cmd;
    cmd_pub_->publish(stamped);
  }

  void onTimer()
  {
    const auto t = now();
    const double elapsed = (t - start_time_).seconds();

    if (hazard_active_ && t >= hazard_clear_time_) {
      hazard_active_ = false;
    }

    if (elapsed > max_run_time_sec_) {
      world_state_ = static_cast<int>(WorldState::DONE);
    } else if (hazard_active_) {
      world_state_ = static_cast<int>(WorldState::HAZARD_STOP);
    } else if (follow_enabled_ && got_follow_cmd_) {
      world_state_ = static_cast<int>(WorldState::FOLLOW);
    } else {
      world_state_ = static_cast<int>(WorldState::IDLE);
    }

    geometry_msgs::msg::Twist cmd;

    switch (static_cast<WorldState>(world_state_)) {

      case WorldState::IDLE:
        publishStamped(cmd, t);
        break;

      case WorldState::FOLLOW:
        publishStamped(last_follow_cmd_, t);
        break;

      case WorldState::HAZARD_STOP:
        publishStamped(cmd, t);
        break;

      case WorldState::DONE:
        publishStamped(cmd, t);
        
        break;
    }
  }

  std::string follow_cmd_topic_;
  std::string cmd_vel_topic_;
  std::string hazard_topic_;
  std::string cmd_frame_id_;

  double max_run_time_sec_;
  double publish_rate_hz_;
  double hazard_timeout_sec_;

  bool follow_enabled_;
  bool hazard_active_;
  bool got_follow_cmd_;

  int world_state_;

  rclcpp::Time start_time_;
  rclcpp::Time hazard_clear_time_;

  geometry_msgs::msg::Twist last_follow_cmd_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr follower_sub_;
  rclcpp::Subscription<irobot_create_msgs::msg::HazardDetectionVector>::SharedPtr hazard_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};
