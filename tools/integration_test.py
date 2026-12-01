#!/usr/bin/env python3
"""Synthetic ROS graph test; publishes only /target_test/*, never aircraft commands."""
import math
import os
import subprocess
import time
import numpy as np
import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import QuaternionStamped
from cv_bridge import CvBridge
from target_bearing.msg import Target
from ament_index_python.packages import get_package_prefix


def main():
    rclpy.init()
    node = rclpy.create_node('target_integration_test')
    bridge = CvBridge()
    results, overlays = [], []
    node.create_subscription(Target, '/target_test/bearings', results.append, qos_profile_sensor_data)
    node.create_subscription(Image, '/target_test/annotated', overlays.append, qos_profile_sensor_data)
    image_pub = node.create_publisher(Image, '/target_test/image', qos_profile_sensor_data)
    pose_pub = node.create_publisher(QuaternionStamped, '/target_test/attitude', qos_profile_sensor_data)
    executable = os.path.join(get_package_prefix('target_bearing'), 'lib', 'target_bearing', 'bearing_node')
    command = [executable, '--ros-args']
    params = {
        'topics.image': '/target_test/image', 'topics.attitude': '/target_test/attitude',
        'topics.camera_info': '/target_test/info', 'topics.bearings': '/target_test/bearings',
        'topics.annotated': '/target_test/annotated', 'calibration.confirmed': 'true',
        'calibration.use_camera_info': 'false', 'calibration.width': '352', 'calibration.height': '288',
        'calibration.intrinsics': '[200.0, 200.0, 176.0, 144.0]', 'sync.wait_for_attitude_ms': '15',
        # Separate ROS scheduling/overlay checks from the default 200 ms limit,
        # which kalman_test verifies with deterministic image intervals.
        'tracking.prediction_max_ms': '500.0',
        'tracking.prediction_max_frames': '2',  # Exercise a small explicit frame cap.
    }
    for key, value in params.items():
        command += ['-p', f'{key}:={value}']
    process = subprocess.Popen(command)
    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
    def publish(image, attitude=True, stale=False, yaw=math.pi / 2):
        stamp = node.get_clock().now().to_msg()
        if stale:
            stamp.sec -= 2
        if attitude:
            q = QuaternionStamped()
            q.header.stamp = stamp
            q.header.frame_id = 'ned'
            q.quaternion.w, q.quaternion.z = math.cos(yaw / 2), math.sin(yaw / 2)
            pose_pub.publish(q)
        msg = bridge.cv2_to_imgmsg(image, 'bgr8')
        msg.header.stamp, msg.header.frame_id = stamp, 'camera_optical'
        image_pub.publish(msg)
        return stamp
    def frame(image, attitude=True, yaw=math.pi / 2):
        stamp = publish(image, attitude=attitude, yaw=yaw)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            if results and results[-1].header.stamp == stamp:
                return results[-1]
        raise AssertionError('no result for current image')
    try:
        spin(2)
        assert process.poll() is None, 'node failed to start'
        image = np.full((288, 352, 3), (200, 160, 110), np.uint8)
        cv2.circle(image, (176, 204), 22, (25, 25, 25), -1)
        for _ in range(15):
            publish(image)
            spin(0.025)
        assert results, 'no bearing messages'
        result = results[-1]
        assert result.detected and result.confirmed, result
        assert set(result.get_fields_and_field_types()) == {
            'header', 'detected', 'predicted', 'confirmed', 'attitude_valid',
            'bearing_valid', 'yaw_valid', 'pitch', 'yaw',
        }, 'unexpected target message fields'
        b = result
        assert b.bearing_valid and b.yaw_valid, result
        assert abs(b.yaw - math.pi / 2) < 0.02, b
        assert abs(b.pitch - math.atan2(1, 0.3)) < 0.02, b
        assert result.header.frame_id == 'aircraft_ned'
        assert overlays and overlays[-1].header.frame_id == 'camera_optical'
        # Bridge two misses, publish current-time angles and retain confirmation on recovery.
        blank = np.full_like(image, (200, 160, 110))
        for _ in range(2):
            spin(0.04)  # Ensure this prediction frame is eligible for annotation.
            predicted = frame(blank, yaw=0)
            assert not predicted.detected and predicted.predicted and predicted.confirmed
            assert predicted.bearing_valid and predicted.yaw_valid
            assert abs(predicted.pitch - result.pitch) < 0.02
            assert abs(predicted.yaw) < 0.02, 'prediction did not use current aircraft attitude'
            spin(0.01)
            forecast_images = [m for m in overlays if m.header.stamp == predicted.header.stamp]
            assert forecast_images, 'predicted overlay missing'
            painted_prediction = bridge.imgmsg_to_cv2(forecast_images[-1], 'bgr8')
            assert np.array_equal(painted_prediction[204, 176], (0, 165, 255)), 'prediction cross not orange'
        recovered = frame(image)
        assert recovered.detected and not recovered.predicted and recovered.confirmed, recovered
        for _ in range(3):
            expired = frame(blank)
        assert not expired.detected and not expired.predicted and not expired.confirmed
        assert not expired.bearing_valid and math.isnan(expired.pitch)
        for _ in range(4):
            frame(image)
        spin(0.06)
        missing_pose = frame(blank, attitude=False)
        assert missing_pose.predicted and not missing_pose.attitude_valid
        assert not missing_pose.bearing_valid and math.isnan(missing_pose.pitch)
        for _ in range(4):
            frame(image)
        # Annotate only the confirmed selection, not a second genuine candidate.
        cv2.circle(image, (60, 120), 10, (25, 25, 25), -1)
        for _ in range(8):
            publish(image)
            spin(0.04)
        assert results[-1].detected and results[-1].confirmed
        assert abs(results[-1].yaw - math.pi / 2) < 0.02
        assert abs(results[-1].pitch - math.atan2(1, 0.3)) < 0.02
        assert not hasattr(results[-1], 'targets'), 'candidate array must not be published'
        painted = bridge.imgmsg_to_cv2(overlays[-1], 'bgr8')
        assert np.array_equal(painted[90:150, 30:90], image[90:150, 30:90]), 'unselected target was annotated'
        assert np.any(np.all(painted[175:235, 145:205] == (0, 255, 0), axis=2)), 'locked rectangle missing'
        assert np.array_equal(painted[204, 176], (0, 255, 0)), 'locked centroid cross missing'
        assert np.any(painted[:20] != image[:20]), 'FPS text missing'
        # A vertical ray publishes numeric yaw=0, while its direction-valid flag stays false.
        image = np.full_like(image, (200, 160, 110))
        cv2.circle(image, (176, 144), 22, (25, 25, 25), -1)
        for _ in range(8):
            publish(image)
            spin(0.04)
        result = results[-1]
        assert result.detected and result.confirmed, result
        b = result
        assert b.bearing_valid and not b.yaw_valid and b.yaw == 0.0, b
        assert abs(b.pitch - math.pi / 2) < 1e-5, b
        # Keep area-centroid semantics for a hollow shape: its center is intentionally sky.
        image = np.full((288, 352, 3), (200, 160, 110), np.uint8)
        cv2.ellipse(image, (176, 144), (55, 38), 0, 0, 360, (25, 25, 25), 10)
        for _ in range(8):
            publish(image)
            spin(0.03)
        result = results[-1]
        assert result.detected and result.confirmed, result
        b = result
        assert b.bearing_valid, b
        assert abs(b.pitch - math.pi / 2) < 0.02, b
        assert np.array_equal(image[144, 176], (200, 160, 110))
        spin(0.2)
        image = np.full_like(image, (200, 160, 110))
        cv2.circle(image, (216, 184), 22, (25, 25, 25), -1)
        for _ in range(8):
            publish(image, attitude=False)
            spin(0.04)
        assert not results[-1].attitude_valid, results[-1]
        assert results[-1].detected and results[-1].confirmed
        assert not results[-1].bearing_valid and not results[-1].yaw_valid
        assert math.isnan(results[-1].pitch) and math.isnan(results[-1].yaw)
        # Missing attitude is Euler(0,0,0) only in the overlay; the ROS angles stay invalid.
        b = results[-1]
        x, y = (216 - 176) / 200, (184 - 144) / 200
        p, yaw = math.degrees(math.atan2(1, math.hypot(x, y))), math.degrees(math.atan2(x, y))
        expected = image.copy()
        cv2.putText(expected, f'P {p:.1f} Y {yaw:.1f} deg', (5, 34), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 0), 1)
        painted = bridge.imgmsg_to_cv2(overlays[-1], 'bgr8')
        assert np.array_equal(painted[21:38], expected[21:38]), 'zero-attitude preview angles incorrect'
        assert np.array_equal(painted[39:60], image[39:60]), 'status warning still drawn'
        if os.environ.get('OVERLAY_TEST_OUTPUT'):
            assert cv2.imwrite(os.environ['OVERLAY_TEST_OUTPUT'], painted)
        publish(image, stale=True)
        spin(0.1)
        assert not results[-1].detected and not results[-1].confirmed
        assert not results[-1].bearing_valid and math.isnan(results[-1].pitch) and math.isnan(results[-1].yaw)
        blank = np.full_like(image, (200, 160, 110))
        publish(blank)
        spin(0.1)
        assert not results[-1].detected and not results[-1].bearing_valid
        assert math.isnan(results[-1].pitch) and math.isnan(results[-1].yaw)
        indoor = np.full_like(image, (210, 210, 210))
        cv2.circle(indoor, (176, 144), 22, (20, 20, 20), -1)
        publish(indoor)
        spin(0.1)
        assert results[-1].detected and results[-1].attitude_valid, results[-1]
        assert results[-1].bearing_valid
        print('PASS: measured/predicted Target interface / two-frame prediction and recovery / prediction expiry and missing attitude / ROS NED angles / hollow centroid / locked-only box and centroid cross / FPS / display-only zero-attitude preview / hidden warning / invalid ROS angles preserved / stale image / no target / non-sky detection')
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
