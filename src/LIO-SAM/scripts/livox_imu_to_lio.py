#!/usr/bin/env python3
"""Convert the filtered Livox bag IMU to SI units in the leveled lidar frame."""

import copy
import math

import rospy
from sensor_msgs.msg import Imu
from tf.transformations import quaternion_multiply


_HALF_SQRT_2 = math.sqrt(0.5)
_IMU_FROM_BASE = (0.0, -_HALF_SQRT_2, 0.0, _HALF_SQRT_2)
_AXES = (2, 1, 0)
_SIGNS = (1, 1, -1)


def rotate_vector(vector):
    """Apply R_y(+90 deg): raw -X gravity becomes leveled +Z."""
    return vector.z, vector.y, -vector.x


def rotate_covariance(covariance, scale=1.0):
    if covariance[0] == -1.0:  # ROS sentinel for unavailable covariance.
        return list(covariance)
    return [
        scale * scale * _SIGNS[row] * _SIGNS[col] * covariance[3 * _AXES[row] + _AXES[col]]
        for row in range(3)
        for col in range(3)
    ]


def transform_imu(msg, gravity, output_frame):
    q = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
    q_norm = math.sqrt(sum(value * value for value in q))
    if not math.isfinite(q_norm) or q_norm < 0.1:
        return None

    out = copy.deepcopy(msg)
    out.header.frame_id = output_frame

    # Livox acceleration is in g; sensor_msgs/Imu and GTSAM require m/s^2.
    ax, ay, az = rotate_vector(msg.linear_acceleration)
    out.linear_acceleration.x = ax * gravity
    out.linear_acceleration.y = ay * gravity
    out.linear_acceleration.z = az * gravity
    out.linear_acceleration_covariance = rotate_covariance(msg.linear_acceleration_covariance, gravity)

    gx, gy, gz = rotate_vector(msg.angular_velocity)
    out.angular_velocity.x = gx
    out.angular_velocity.y = gy
    out.angular_velocity.z = gz
    out.angular_velocity_covariance = rotate_covariance(msg.angular_velocity_covariance)

    # q_world_base = q_world_imu * q_imu_base; apply the same mounting rotation as the cloud.
    q_out = quaternion_multiply(tuple(value / q_norm for value in q), _IMU_FROM_BASE)
    out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = q_out
    out.orientation_covariance = rotate_covariance(msg.orientation_covariance)
    return out


class LivoxImuToLio:
    def __init__(self):
        self.gravity = rospy.get_param("/lio_sam/imuGravity", 9.80511)
        self.output_frame = rospy.get_param("~output_frame", "base_link")
        input_topic = rospy.get_param("~input_topic", "/livox/imu_attitude_raw")
        output_topic = rospy.get_param("~output_topic", "/livox/imu_attitude")
        self.publisher = rospy.Publisher(output_topic, Imu, queue_size=2000)
        self.subscriber = rospy.Subscriber(input_topic, Imu, self.callback, queue_size=2000)

    def callback(self, msg):
        converted = transform_imu(msg, self.gravity, self.output_frame)
        if converted is None:
            rospy.logwarn_throttle(1.0, "Dropping Livox IMU sample with invalid orientation")
            return
        self.publisher.publish(converted)


if __name__ == "__main__":
    rospy.init_node("livox_imu_to_lio")
    LivoxImuToLio()
    rospy.spin()
