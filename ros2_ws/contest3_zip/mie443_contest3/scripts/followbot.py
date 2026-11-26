#!/usr/bin/env python3

# Adapted from https://github.com/turtlebot/turtlebot4_examples (FollowBot)
# Runs the TurtleBot4 MobileNet-based person follower on ROS 2.

import threading
import time
from enum import Enum

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default

from depthai_ros_msgs.msg import SpatialDetectionArray
from vision_msgs.msg import Detection2DArray
from turtlebot4_msgs.msg import UserLed
from geometry_msgs.msg import Twist
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus


class State(Enum):
    SEARCHING = 0
    FOLLOWING = 1
    TRACKING = 2
    REVERSING = 3


class Direction(Enum):
    FORWARD = 0
    FORWARD_LEFT = 1
    FORWARD_RIGHT = 2
    LEFT = 3
    RIGHT = 4
    UNKNOWN = 5


class FollowBot(Node):
    image_width = 300
    image_height = 300
    fps = 15
    confidence = 0.80

    is_docked = False

    target = None
    target_direction = Direction.UNKNOWN
    target_distance = 0.0
    last_target_direction = Direction.UNKNOWN
    state = State.SEARCHING

    forward_margin_px = 20
    forward_turn_margin_px = 75
    reverse_thresh = 1.2
    follow_thresh = 1.6
    thresh_hysteresis = 0.05

    def __init__(self):
        super().__init__("followbot")

        detection_topic = self.declare_parameter(
            "detection_topic", "/color/mobilenet_spatial_detections"
        ).get_parameter_value().string_value
        dock_topic = self.declare_parameter("dock_topic", "/dock_status").get_parameter_value().string_value
        self.cmd_vel_topic = self.declare_parameter(
            "cmd_vel_topic", "/person_follower/cmd_vel"
        ).get_parameter_value().string_value
        auto_undock = self.declare_parameter("auto_undock", True).get_parameter_value().bool_value

        # Try to subscribe as SpatialDetectionArray first; if the topic is 2D-only, fall back.
        self.spatial_sub = None
        try:
            self.spatial_sub = self.create_subscription(
                SpatialDetectionArray, detection_topic, self.mobilenetCallback, qos_profile_sensor_data
            )
        except Exception as exc:
            self.get_logger().warn(
                f"Failed to subscribe as SpatialDetectionArray on {detection_topic}: {exc}. Falling back to 2D detections."
            )

        if self.spatial_sub is None:
            self.create_subscription(
                Detection2DArray, detection_topic, self.detection2dCallback, qos_profile_sensor_data
            )
        self.create_subscription(DockStatus, dock_topic, self.dockCallback, qos_profile_sensor_data)

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, qos_profile_system_default)
        self.user_led_pub = self.create_publisher(UserLed, "/hmi/led", qos_profile_sensor_data)

        self.undock_action_client = ActionClient(self, Undock, "/undock")

        if auto_undock:
            thread = threading.Thread(target=self.undock)
            thread.daemon = True
            thread.start()

        self.get_logger().info(
            f"FollowBot listening on {detection_topic} and publishing cmd_vel to {self.cmd_vel_topic}"
        )

    def dockCallback(self, msg: DockStatus):
        self.is_docked = msg.is_docked

    def setLed(self, led, color, period, duty):
        msg = UserLed()
        msg.led = led
        msg.color = color
        msg.blink_period = period
        msg.duty_cycle = duty

        self.user_led_pub.publish(msg)

    def drive(self, linear_x, angular_z):
        msg = Twist()
        msg.angular.z = angular_z
        msg.linear.x = linear_x
        self.cmd_vel_pub.publish(msg)

    def undock(self):
        self.undock_action_client.wait_for_server()
        undock_goal_result = self.undock_action_client.send_goal(Undock.Goal())
        if undock_goal_result.result.is_docked:
            self.get_logger().warn("Undocking failed")

    def setTargetDirection(self):
        if self.target is None:
            self.target_direction = Direction.UNKNOWN
            return

        if self.target_direction is not Direction.UNKNOWN:
            self.last_target_direction = self.target_direction

        center_dist = self.target.bbox.center.x - self.image_width / 2

        if abs(center_dist) < self.forward_margin_px:
            self.target_direction = Direction.FORWARD
        elif abs(center_dist) < self.forward_turn_margin_px:
            if center_dist >= 0.0:
                self.target_direction = Direction.FORWARD_RIGHT
            else:
                self.target_direction = Direction.FORWARD_LEFT
        else:
            if center_dist >= 0.0:
                self.target_direction = Direction.RIGHT
            else:
                self.target_direction = Direction.LEFT

    def stateMachine(self):
        if self.state == State.SEARCHING:
            if self.target_direction == Direction.UNKNOWN:
                if (
                    self.last_target_direction == Direction.UNKNOWN
                    or self.last_target_direction == Direction.RIGHT
                    or self.last_target_direction == Direction.FORWARD_RIGHT
                    or self.last_target_direction == Direction.FORWARD
                ):
                    self.drive(0.0, -0.75)
                    self.setLed(0, 1, 500, 0.5)
                    self.setLed(1, 0, 500, 0.5)
                else:
                    self.drive(0.0, 0.75)
                    self.setLed(0, 0, 500, 0.5)
                    self.setLed(1, 1, 500, 0.5)
            else:
                if self.target_distance < self.reverse_thresh - self.thresh_hysteresis:
                    self.state = State.REVERSING
                elif self.target_distance > self.follow_thresh + self.thresh_hysteresis:
                    self.state = State.FOLLOWING
                else:
                    self.state = State.TRACKING
        elif self.state == State.FOLLOWING:
            if self.target_direction == Direction.UNKNOWN:
                self.state = State.SEARCHING
            else:
                if self.target_distance < self.follow_thresh - self.thresh_hysteresis:
                    self.state = State.TRACKING
                else:
                    if self.target_direction == Direction.FORWARD:
                        self.drive(0.3, 0.0)
                        self.setLed(0, 1, 1000, 1.0)
                        self.setLed(1, 1, 1000, 1.0)
                    elif self.target_direction == Direction.FORWARD_LEFT:
                        self.drive(0.2, 0.2)
                        self.setLed(0, 1, 1000, 1.0)
                        self.setLed(1, 1, 1000, 0.5)
                    elif self.target_direction == Direction.FORWARD_RIGHT:
                        self.drive(0.2, -0.2)
                        self.setLed(0, 1, 1000, 0.5)
                        self.setLed(1, 1, 1000, 1.0)
                    elif self.target_direction == Direction.RIGHT:
                        self.drive(0.0, -0.3)
                        self.setLed(0, 1, 1000, 0.5)
                        self.setLed(1, 0, 1000, 0.5)
                    else:
                        self.drive(0.0, 0.3)
                        self.setLed(0, 0, 1000, 0.5)
                        self.setLed(1, 1, 1000, 0.5)
        elif self.state == State.TRACKING:
            if self.target_direction == Direction.UNKNOWN:
                self.state = State.SEARCHING
            else:
                if self.target_distance < self.reverse_thresh - self.thresh_hysteresis:
                    self.state = State.REVERSING
                elif self.target_distance > self.follow_thresh + self.thresh_hysteresis:
                    self.state = State.FOLLOWING
                else:
                    if self.target_direction == Direction.FORWARD:
                        self.drive(0.0, 0.0)
                        self.setLed(0, 0, 1000, 0.0)
                        self.setLed(1, 2, 1000, 1.0)
                    elif self.target_direction == Direction.FORWARD_LEFT:
                        self.drive(0.0, 0.2)
                        self.setLed(0, 1, 1000, 1.0)
                        self.setLed(1, 1, 1000, 0.5)
                    elif self.target_direction == Direction.FORWARD_RIGHT:
                        self.drive(0.0, -0.2)
                        self.setLed(0, 1, 1000, 0.5)
                        self.setLed(1, 1, 1000, 1.0)
                    elif self.target_direction == Direction.RIGHT:
                        self.drive(0.0, -0.3)
                        self.setLed(0, 1, 1000, 0.5)
                        self.setLed(1, 0, 1000, 0.5)
                    else:
                        self.drive(0.0, 0.3)
                        self.setLed(0, 0, 1000, 0.5)
                        self.setLed(1, 1, 1000, 0.5)
        elif self.state == State.REVERSING:
            if self.target_direction == Direction.UNKNOWN:
                self.state = State.SEARCHING
            else:
                if self.target_distance > self.reverse_thresh + self.thresh_hysteresis:
                    self.state = State.TRACKING
                else:
                    if self.target_direction == Direction.FORWARD:
                        self.drive(-0.2, 0.0)
                        self.setLed(0, 0, 1000, 0.0)
                        self.setLed(1, 2, 1000, 1.0)
                    elif self.target_direction == Direction.FORWARD_LEFT:
                        self.drive(-0.2, 0.2)
                        self.setLed(0, 1, 1000, 1.0)
                        self.setLed(1, 1, 1000, 0.5)
                    elif self.target_direction == Direction.FORWARD_RIGHT:
                        self.drive(-0.2, -0.2)
                        self.setLed(0, 1, 1000, 0.5)
                        self.setLed(1, 1, 1000, 1.0)
                    elif self.target_direction == Direction.RIGHT:
                        self.drive(-0.1, -0.3)
                        self.setLed(0, 1, 1000, 0.5)
                        self.setLed(1, 0, 1000, 0.5)
                    else:
                        self.drive(-0.1, 0.3)
                        self.setLed(0, 0, 1000, 0.5)
                        self.setLed(1, 1, 1000, 0.5)

    def mobilenetCallback(self, msg: SpatialDetectionArray):
        self.target = None

        # Search for a person detection
        for detection in msg.detections:
            if not detection.results:
                continue

            res = detection.results[0]
            # Handle both numeric ids and string class_ids used by different DepthAI pipelines.
            class_id = getattr(res, "class_id", None)
            id_field = getattr(res, "id", None)
            score = getattr(res, "score", 0.0)

            is_person = False
            if isinstance(id_field, int):
                is_person = id_field == 15  # COCO person id
            elif isinstance(id_field, str):
                is_person = id_field in ("15", "person", "Person")

            if isinstance(class_id, str):
                is_person = is_person or class_id in ("15", "person", "Person")

            if is_person and score > self.confidence:
                self.target = detection
                break

        self.setTargetDirection()

        if self.target is None:
            self.target_distance = 0.0
        else:
            if len(self.target.position) > 0:
                self.target_distance = self.target.position.z

        self.stateMachine()

    def detection2dCallback(self, msg: Detection2DArray):
        # Handle 2D-only detections (e.g., /color/mobilenet_detections). No depth available.
        self.target = None

        for detection in msg.detections:
            if not detection.results:
                continue

            res = detection.results[0]
            class_id = getattr(res.hypothesis, "class_id", "")
            score = getattr(res.hypothesis, "score", 0.0)

            # Accept person-like labels
            if class_id in ("15", "person", "Person") and score > self.confidence:
                self.target = detection
                break

        if self.target is None:
            self.target_direction = Direction.UNKNOWN
            self.target_distance = 0.0
            self.stateMachine()
            return

        # Center of bbox drives angular; assume a nominal distance and use TRACKING logic.
        bbox = self.target.bbox
        center_dist = bbox.center.position.x - bbox.size_x / 2.0 if bbox.size_x else 0.0
        # Map pixels to direction similar to spatial callback
        if abs(center_dist) < self.forward_margin_px:
            self.target_direction = Direction.FORWARD
        elif abs(center_dist) < self.forward_turn_margin_px:
            self.target_direction = Direction.FORWARD_RIGHT if center_dist >= 0 else Direction.FORWARD_LEFT
        else:
            self.target_direction = Direction.RIGHT if center_dist >= 0 else Direction.LEFT

        # Without depth, set a nominal distance to trigger FOLLOWING behaviour.
        self.target_distance = self.follow_thresh + self.thresh_hysteresis
        self.state = State.FOLLOWING if self.state == State.SEARCHING else self.state
        self.stateMachine()

    def spin(self):
        rclpy.spin(self)


def main(args=None):
    rclpy.init(args=args)
    followbot_node = FollowBot()

    try:
        followbot_node.spin()
    except KeyboardInterrupt:
        followbot_node.get_logger().info("Shutting down FollowBot")
    finally:
        followbot_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
