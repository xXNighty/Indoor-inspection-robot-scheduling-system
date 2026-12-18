import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState

from inspection_interfaces.msg import InspectionStatus
from inspection_interfaces.srv import DispatchTask


def quaternion_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class TaskScheduler(Node):
    def __init__(self):
        super().__init__('task_scheduler')

        self.declare_parameter('waypoints', [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0])
        self.declare_parameter('speed', 0.3)
        self.declare_parameter('waypoint_dwell', 2.0)
        self.declare_parameter('tolerance', 0.08)
        self.declare_parameter('inspection_loop', False)
        self.declare_parameter('auto_start', True)

        flat = self.get_parameter('waypoints').get_parameter_value().double_array_value
        self.waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
        if not self.waypoints:
            self.get_logger().error('waypoints parameter is empty')
            raise RuntimeError('waypoints parameter is empty')

        self.default_speed = float(self.get_parameter('speed').value)
        self.waypoint_dwell = float(self.get_parameter('waypoint_dwell').value)
        self.tolerance = float(self.get_parameter('tolerance').value)
        self.inspection_loop = bool(self.get_parameter('inspection_loop').value)

        self.pose = (0.0, 0.0, 0.0)
        self.battery = 100.0
        self.state = 'IDLE'
        self.task_id = ''
        self.queue = []
        self.current_index = 0
        self.task_speed = 0.0
        self.arrive_time = self.get_clock().now()
        self.complete_time = self.get_clock().now()
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(InspectionStatus, '/inspection_status', 10)

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.battery_sub = self.create_subscription(BatteryState, '/battery_state', self.battery_cb, 10)
        self.dispatch_srv = self.create_service(DispatchTask, '/dispatch_task', self.dispatch_cb)

        self.create_timer(1.0 / 20.0, self.control_cb)
        self.create_timer(1.0 / 10.0, self.status_cb)
        self.auto_timer = None
        if bool(self.get_parameter('auto_start').value):
            self.auto_timer = self.create_timer(1.5, self.auto_start_cb)

        self.get_logger().info('Task scheduler ready')

    def odom_cb(self, msg):
        self.pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            quaternion_to_yaw(msg.pose.pose.orientation),
        )

    def battery_cb(self, msg):
        self.battery = max(0.0, min(100.0, float(msg.percentage) * 100.0))

    def _accept_task(self, task_id, indices, speed):
        self.task_id = task_id
        self.queue = list(indices)
        self.current_index = 0
        self.task_speed = float(speed)
        self.state = 'MOVING'
        self.get_logger().info(f'Accepted task {task_id}: {self.queue}')

    def auto_start_cb(self):
        if self.auto_timer is not None:
            self.auto_timer.cancel()
        if self.state == 'IDLE':
            self._accept_task('demo_patrol', list(range(len(self.waypoints))), self.default_speed)

    def dispatch_cb(self, request, response):
        if self.state not in ('IDLE', 'COMPLETE'):
            response.success = False
            response.message = 'Robot is busy'
            return response

        indices = [int(i) for i in request.waypoint_indices]
        if not indices:
            response.success = False
            response.message = 'waypoint_indices is empty'
            return response
        if any(i < 0 or i >= len(self.waypoints) for i in indices):
            response.success = False
            response.message = f'waypoint index must be in [0, {len(self.waypoints) - 1}]'
            return response
        if request.speed <= 0.0:
            response.success = False
            response.message = 'speed must be greater than 0'
            return response

        self._accept_task(request.task_id, indices, request.speed)
        response.success = True
        response.message = 'Task accepted'
        return response

    def _stop_cmd(self):
        cmd = Twist()
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.cmd_pub.publish(cmd)

    def control_cb(self):
        now = self.get_clock().now()

        if self.state == 'MOVING':
            target = self.waypoints[self.queue[self.current_index]]
            x, y, theta = self.pose
            dx = target[0] - x
            dy = target[1] - y
            dist = math.hypot(dx, dy)
            angle_to_goal = math.atan2(dy, dx)
            angle_error = normalize_angle(angle_to_goal - theta)

            if dist <= self.tolerance:
                self._stop_cmd()
                self.state = 'WAITING'
                self.arrive_time = now
            else:
                cmd = Twist()
                cmd.linear.x = self.task_speed * max(0.0, 1.0 - abs(angle_error) / 1.2)
                cmd.angular.z = max(-1.0, min(1.0, 2.0 * angle_error))
                self.linear_velocity = cmd.linear.x
                self.angular_velocity = cmd.angular.z
                self.cmd_pub.publish(cmd)

        elif self.state == 'WAITING':
            self._stop_cmd()
            if now - self.arrive_time >= Duration(seconds=self.waypoint_dwell):
                self.current_index += 1
                if self.current_index >= len(self.queue):
                    if self.inspection_loop:
                        self.current_index = 0
                        self.state = 'MOVING'
                    else:
                        self.state = 'COMPLETE'
                        self.complete_time = now
                else:
                    self.state = 'MOVING'

        elif self.state == 'COMPLETE':
            self._stop_cmd()
            if now - self.complete_time >= Duration(seconds=1.0):
                self.state = 'IDLE'
                self.task_id = ''
                self.queue = []
                self.current_index = -1

    def status_cb(self):
        msg = InspectionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.robot_id = 'inspection_robot'
        msg.task_id = self.task_id
        msg.state = self.state
        if self.queue and 0 <= self.current_index < len(self.queue):
            msg.current_waypoint = self.queue[self.current_index]
        else:
            msg.current_waypoint = -1
        msg.battery = self.battery
        msg.x, msg.y, msg.theta = self.pose
        msg.linear_velocity = self.linear_velocity
        msg.angular_velocity = self.angular_velocity
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskScheduler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
