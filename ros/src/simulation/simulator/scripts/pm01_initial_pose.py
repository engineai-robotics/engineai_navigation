#!/usr/bin/env python3
# Copyright 2026 EngineAI
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


# SDK default_joint_q order: J00 through J23.
NOMINAL_POSITIONS = [
    -0.06, 0.0, 0.0, 0.12, -0.06, 0.0,
    -0.06, 0.0, 0.0, 0.12, -0.06, 0.0,
    0.0,
    0.0, 0.15, 0.0, -0.25, 0.0,
    0.0, -0.15, 0.0, -0.25, 0.0,
    0.0,
]


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('pm01_initial_pose')
        command_topic = self.declare_parameter(
            'command_topic', '/pm01_sdk_pd_controller/commands'
        ).value
        self.duration = float(self.declare_parameter('duration', 8.0).value)
        publish_rate = float(self.declare_parameter('publish_rate', 100.0).value)
        self.started_at = time.monotonic()
        self.publisher = self.create_publisher(
            Float64MultiArray, command_topic, 10
        )
        self.timer = self.create_timer(
            1.0 / max(publish_rate, 1.0), self.publish_pose
        )

    def publish_pose(self):
        self.publisher.publish(Float64MultiArray(data=NOMINAL_POSITIONS))
        if time.monotonic() - self.started_at >= self.duration:
            self.get_logger().info('Initial pose command published')
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
