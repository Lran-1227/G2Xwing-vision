#!/usr/bin/env python3
"""PX4 VehicleAttitude -> geometry_msgs/QuaternionStamped (FRD->NED) 适配节点。

把 PX4 的 /fmu/out/vehicle_attitude 转成 target_bearing 包要的
/aircraft/attitude_ned (QuaternionStamped)：

  - PX4 的 q = [w, x, y, z]，ROS 的 Quaternion = [x, y, z, w]，需重排；
  - header.frame_id = "ned"（对应 target.yaml 的 geometry.attitude_frame）；
  - 用当前仿真时间(/clock)重新盖时间戳，和 Gazebo 图像的仿真时间戳对齐。

用法：
  source /opt/ros/jazzy/setup.bash
  source ~/ws_ros2/install/setup.bash        # 提供 px4_msgs
  python3 attitude_bridge.py --ros-args -p use_sim_time:=true
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleAttitude
from geometry_msgs.msg import QuaternionStamped


class AttitudeBridge(Node):
    def __init__(self):
        super().__init__('attitude_bridge')
        self._sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self._on_attitude,
            qos_profile_sensor_data,
        )
        self._pub = self.create_publisher(
            QuaternionStamped,
            '/aircraft/attitude_ned',
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            'bridging /fmu/out/vehicle_attitude -> /aircraft/attitude_ned (frame_id=ned)')

    def _on_attitude(self, msg: VehicleAttitude):
        out = QuaternionStamped()
        # 仿真时间重新盖戳：PX4 用墙钟微秒，与 Gazebo 图像(仿真时间)不同 epoch，
        # 必须用 /clock 的仿真时间，target_bearing 才能把姿态和图像插值对齐。
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'ned'
        out.quaternion.x = float(msg.q[1])
        out.quaternion.y = float(msg.q[2])
        out.quaternion.z = float(msg.q[3])
        out.quaternion.w = float(msg.q[0])
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = AttitudeBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
