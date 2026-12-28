"""ROS 2 node: judge lifting and carrying from the LiDARs and the load sensor.

In:   /target_car/state, /odom   position of the car above the robot
      /lift/load                 WrenchStamped, force and torque below the pads
      /lift/joints               JointState, heights of the three lift stages
      /lift/request              Bool, repeated by scripts/drive.py: true = car should be up
Out:  /lift/state                String (JSON): phase, proposed height, whether driving is allowed

It proposes only. scripts/drive.py commands the lift and can always lower it without this node.
"""
import json

import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from align_controller import make_view
from lift_logic import CARRY_WINDOW, EMPTY_MASS, LiftGuard, LoadCell, Motion, Position


class LiftMonitor(Node):
    def __init__(self):
        super().__init__('lift_monitor')
        self.guard, self.cell, self.motion = LiftGuard(), LoadCell(), Motion()
        self.car = self.odom = self.height = None
        self.request = False
        self.last = 0.
        self.create_subscription(String, '/target_car/state', self.on_car, 5)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(WrenchStamped, '/lift/load', self.on_load, 50)
        self.create_subscription(JointState, '/lift/joints', self.on_joints, 5)
        self.create_subscription(Bool, '/lift/request', self.on_request, 5)
        self.state = self.create_publisher(String, '/lift/state', 5)
        self.create_timer(.05, self.update)

    def on_car(self, m):
        self.car = json.loads(m.data)

    def on_odom(self, m):
        self.odom = m
        self.motion.add(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.twist.twist.linear.x, m.twist.twist.angular.z)

    def on_load(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.cell.add(t, m.wrench.force.z, m.wrench.torque.x, m.wrench.torque.y)

    def on_joints(self, m):
        self.height = sum(m.position)

    def on_request(self, m):
        self.request = m.data

    def update(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if t < self.last:
            self.guard = LiftGuard()                    # simulation was restarted
        self.last = t
        if self.height is None:
            return
        v = make_view(t, self.car, self.odom)
        p = v and Position(v.distance, v.side, v.angle, v.tires, t - v.sighting)
        g = self.guard
        before = g.phase
        g.step(t, self.request, self.height, p, self.cell, self.motion.steady(t))
        load = self.cell.load(t, CARRY_WINDOW)
        if g.phase != before:
            weight = f'{load.mass:.0f} kg at {load.x * 1000:+.0f} / {load.y * 1000:+.0f} mm' if load else 'no load value'
            self.get_logger().info(f'{before} -> {g.phase}  lift {self.height * 1000:.0f} mm, {weight}  {g.note}')
        if g.phase in ('CARRY', 'SLIP') and load:       # car seen from the robot, as moved since lifting
            offset = [load.x - g.reference.x, load.y - g.reference.y]
        else:
            offset = [p.along, -p.side] if p else None
        self.state.publish(String(data=json.dumps(dict(
            phase=g.phase, note=g.note, target=g.target, ready=g.ready(p), drive=g.phase == 'CARRY',
            dimensions=self.car.get('dimensions') if p else None,
            empty=load is None or load.mass < EMPTY_MASS, offset=offset,
            load=load and [round(load.mass), round(load.x, 4), round(load.y, 4)]))))


def main():
    rclpy.init()
    try:
        rclpy.spin(LiftMonitor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                # rclpy has already shut down


if __name__ == '__main__':
    main()
