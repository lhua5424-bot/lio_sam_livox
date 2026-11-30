#!/usr/bin/env python3
"""Convert Livox CustomMsg packets into the PointCloud2 layout used by LIO-SAM."""

import rospy
import sensor_msgs.point_cloud2 as point_cloud2
from livox_ros_driver.msg import CustomMsg
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class LivoxCustomToPointCloud2:
    def __init__(self):
        input_topic = rospy.get_param("~input_topic", "/livox/lidar")
        output_topic = rospy.get_param("~output_topic", "/livox/lidar_points")
        self.level_frame = rospy.get_param("~level_frame", False)
        self.output_frame = rospy.get_param("~output_frame", "base_link")
        self.publisher = rospy.Publisher(output_topic, PointCloud2, queue_size=5)
        self.subscriber = rospy.Subscriber(
            input_topic, CustomMsg, self.callback, queue_size=5, buff_size=2**24
        )
        self.fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
            PointField("intensity", 12, PointField.FLOAT32, 1),
            PointField("ring", 16, PointField.UINT16, 1),
            PointField("time", 18, PointField.FLOAT32, 1),
        ]

    def callback(self, msg):
        if rospy.is_shutdown():
            return
        # Livox offset_time is nanoseconds from the scan start; LIO-SAM expects seconds.
        # 原写法使用 generator；ROS Noetic 的 create_cloud() 会先对 points 调用 len()。
        # points = ((p.x, p.y, p.z, float(p.reflectivity), int(p.line), p.offset_time * 1e-9) for p in msg.points)
        if self.level_frame:
            # Bag mounting: R_y(+90 deg) maps the measured -X gravity to +Z.
            points = [
                (p.z, p.y, -p.x, float(p.reflectivity), int(p.line), p.offset_time * 1e-9)
                for p in msg.points
            ]
            header = Header(seq=msg.header.seq, stamp=msg.header.stamp, frame_id=self.output_frame)
        else:
            points = [
                (p.x, p.y, p.z, float(p.reflectivity), int(p.line), p.offset_time * 1e-9)
                for p in msg.points
            ]
            header = msg.header
        cloud = point_cloud2.create_cloud(header, self.fields, points)
        try:
            self.publisher.publish(cloud)
        except rospy.ROSException:
            if not rospy.is_shutdown():
                raise


if __name__ == "__main__":
    rospy.init_node("livox_custom_to_pointcloud2")
    LivoxCustomToPointCloud2()
    rospy.spin()
