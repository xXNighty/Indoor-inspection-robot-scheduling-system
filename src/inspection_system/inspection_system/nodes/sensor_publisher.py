import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import BatteryState, LaserScan


class SensorPublisher(Node):
    def __init__(self):
        super().__init__('sensor_publisher')

        self.declare_parameter('rate', 10.0)
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('samples', 360)

        self.rate = float(self.get_parameter('rate').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.samples = int(self.get_parameter('samples').value)

        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)

        self.create_timer(1.0 / self.rate, self.scan_cb)
        self.create_timer(1.0 / self.rate, self.battery_cb)

        self.get_logger().info('Sensor publisher ready')

    def scan_cb(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_link'
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = 2.0 * math.pi / self.samples
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / self.rate
        msg.range_min = self.range_min
        msg.range_max = self.range_max

        t = self.get_clock().now().nanoseconds / 1.0e9
        ranges = []
        for i in range(self.samples):
            angle = msg.angle_min + i * msg.angle_increment
            r = 1.5 + 0.5 * abs(math.sin(angle * 2.0 + t)) + 0.1 * math.sin(angle * 5.0)
            ranges.append(max(self.range_min, min(self.range_max, r)))
        msg.ranges = ranges
        self.scan_pub.publish(msg)

    def battery_cb(self):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.voltage = 12.6
        msg.temperature = 25.0
        msg.current = -0.5
        msg.charge = 2.4
        msg.capacity = 2.5
        msg.design_capacity = 2.5
        msg.percentage = 0.96
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True
        self.battery_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
