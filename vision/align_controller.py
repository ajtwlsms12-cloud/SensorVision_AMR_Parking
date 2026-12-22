"""ROS 2 node: propose how to drive under the car found by tire_detector.py.

In:   /target_car/state  String (JSON) from the detector
      /odom              wheel odometry
      /align/active      Bool, repeated while the operator holds the key
Out:  /align/cmd_vel     Twist, a proposal only. Zero unless /align/active is fresh and true.
      /align/state       String, phase and position for the operator

It never commands the robot itself. Whoever forwards /align/cmd_vel keeps the safety checks.
"""
import json
from math import atan2, cos, degrees, sin

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

from align_logic import Aligner, View
from car_tracker import from_frame

KEY_TIMEOUT = .3        # seconds
DATA_TIMEOUT = .5


def make_view(now, car, odom):
    """Combine the detector state and wheel odometry; None if either is missing or old."""
    if not car or not odom or car['pose'] is None:
        return None
    age = max(now - car['time'], now - (odom.header.stamp.sec + 1e-9 * odom.header.stamp.nanosec))
    if age > DATA_TIMEOUT:
        return None
    p, q, t = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist
    x, y, a = from_frame((p.x, p.y, 2 * atan2(q.z, q.w)), *car['pose'])
    return View(now, x * cos(a) + y * sin(a), x * sin(a) - y * cos(a), -a, car['tires'], car['sighting'],
                abs(t.linear.x) + abs(t.angular.z), car['clear_front'], car['clear_rear'], car['target'])


class AlignController(Node):
    def __init__(self):
        super().__init__('align_controller')
        self.logic = Aligner()
        self.car = self.odom = None
        self.held = -1e9
        self.create_subscription(String, '/target_car/state', self.on_car, 5)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(Bool, '/align/active', self.on_active, 5)
        self.command = self.create_publisher(Twist, '/align/cmd_vel', 5)
        self.state = self.create_publisher(String, '/align/state', 5)
        self.create_timer(.05, self.update)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_car(self, m):
        self.car = json.loads(m.data)

    def on_odom(self, m):
        self.odom = m

    def on_active(self, m):
        self.held = self.now() if m.data else -1e9

    def update(self):
        view = make_view(self.now(), self.car, self.odom)
        active = 0 <= self.now() - self.held < KEY_TIMEOUT
        if not active:
            speed, turn = self.logic.idle(view)
        elif view is None:
            speed, turn = self.logic.blind(self.now())
        else:
            speed, turn = self.logic.step(view)
        m = Twist()
        m.linear.x, m.angular.z = float(speed), float(turn)
        self.command.publish(m)
        where = '' if view is None else f'{view.distance:.3f} m  {view.side * 1000:+.0f} mm  {degrees(view.angle):+.2f} deg  '
        self.state.publish(String(data=f'{self.logic.phase if active else "IDLE"}  {where}{self.logic.note}'))


def main():
    rclpy.init()
    try:
        rclpy.spin(AlignController())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                # rclpy has already shut down


if __name__ == '__main__':
    main()
