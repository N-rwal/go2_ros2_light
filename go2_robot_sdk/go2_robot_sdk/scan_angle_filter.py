import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math


class ScanAngleFilter(Node):

    def __init__(self):
        super().__init__('scan_angle_filter')

        # keep rear 180° -> outside [-pi/2, +pi/2]
        self.front_min = -math.pi / 2
        self.front_max = math.pi / 2

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.pub = self.create_publisher(
            LaserScan,
            '/scan_filtered',
            10
        )

    def scan_callback(self, msg):

        filtered = LaserScan()

        # copy metadata
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = msg.range_min
        filtered.range_max = msg.range_max

        filtered.ranges = list(msg.ranges)
        filtered.intensities = list(msg.intensities)

        for i in range(len(filtered.ranges)):

            angle = msg.angle_min + i * msg.angle_increment

            # mask the FRONT 180°
            if self.front_min <= angle <= self.front_max:
                filtered.ranges[i] = float('inf')

        self.pub.publish(filtered)


def main(args=None):
    rclpy.init(args=args)
    node = ScanAngleFilter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
