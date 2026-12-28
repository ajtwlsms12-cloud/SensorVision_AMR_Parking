"""ROS 2 node: show where the car in front of the robot is. It never moves the robot.

In:   /front_lidar/scan, /rear_lidar/scan, TF (odom -> base_link -> LiDARs)
Out:  /target_car/pose     PoseStamped in base_link, only while a car is seen
      /target_car/state    String (JSON) for align_controller.py, position in odom
      /target_car/status   String, "FOUND ..." or "NOT FOUND: reason"
      /target_car/markers  MarkerArray for RViz

Scans of the last half second are merged through wheel odometry. vision/car_tracker.py then finds
the car (vision/tire_fit.py) and keeps following the same one. The simulator's true positions are not used here.
"""
from collections import deque
import json
from math import atan2, cos, degrees, sin

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from car_tracker import CarTracker
from tire_fit import LIDAR_X

WINDOW = .5             # seconds of scans to merge
CORRIDOR = .62          # half width that must be free to drive; car tires are further out
LOOK_AHEAD = .5         # metres beyond the front or rear face
FOUND = (.15, .9, .45)


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def planar(transform):
    """Rotation matrix (for row vectors) and offset of a flat transform."""
    t, q = transform.transform.translation, transform.transform.rotation
    a = 2 * atan2(q.z, q.w)
    return np.array([(cos(a), sin(a)), (-sin(a), cos(a))]), np.array((t.x, t.y))


class TireDetector(Node):
    def __init__(self):
        super().__init__('tire_detector')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.done = None                    # time of the last scan used
        self.waiting = deque(maxlen=20)     # scans whose odometry has not arrived yet
        self.merged = deque()               # (time, LiDAR name, points in odom)
        for name in ('front_lidar', 'rear_lidar'):
            self.create_subscription(LaserScan, f'/{name}/scan', self.on_scan, qos_profile_sensor_data)
        self.pose = self.create_publisher(PoseStamped, '/target_car/pose', 5)
        self.status = self.create_publisher(String, '/target_car/status', 5)
        self.state = self.create_publisher(String, '/target_car/state', 5)
        self.tracker = CarTracker()
        self.markers = self.create_publisher(MarkerArray, '/target_car/markers', 5)
        self.create_timer(.1, self.update)

    def on_scan(self, scan):
        self.waiting.append(scan)

    def collect(self):
        for _ in range(len(self.waiting)):
            scan = self.waiting.popleft()
            try:
                turn, move = planar(self.tf.lookup_transform(
                    'odom', scan.header.frame_id, Time.from_msg(scan.header.stamp)))
            except TransformException:
                self.waiting.append(scan)
                continue
            r = np.array(scan.ranges)
            a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
            ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
            points = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1) @ turn + move
            self.merged.append((seconds(scan.header.stamp), scan.header, points))

    def update(self):
        self.collect()
        if not self.merged:
            return
        newest = max(self.merged, key=lambda m: m[0])
        if newest[0] < self.merged[0][0] - 2 or newest[0] > self.merged[0][0] + 100:
            self.merged.clear()             # simulation was restarted
            self.tracker.reset()
            return
        self.merged = deque(m for m in self.merged if m[0] > newest[0] - WINDOW)
        stamp = newest[1].stamp
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - newest[0] > 1.0:
            return self.show(None, 'no LiDAR data', stamp)
        if newest[0] == self.done:
            return                          # nothing new
        try:
            robot = self.tf.lookup_transform('odom', 'base_link', Time.from_msg(stamp))
        except TransformException:
            return
        names = [m[1].frame_id for m in self.merged]
        scans = max(1, min(names.count(n) for n in set(names)))
        self.done = newest[0]
        turn, move = planar(robot)
        q = robot.transform.rotation
        robot = (*map(float, move), 2 * atan2(q.z, q.w))
        points = (np.concatenate([m[2] for m in self.merged]) - move) @ turn.T
        car, reason = self.tracker.update(newest[0], points, scans, robot)
        lane = points[np.abs(points[:, 1]) < CORRIDOR, 0]
        ahead, behind = lane - LIDAR_X, -lane - LIDAR_X

        def clear(gap):
            return bool(np.count_nonzero((gap > .02) & (gap < LOOK_AHEAD)) < scans)

        self.state.publish(String(data=json.dumps(dict(
            time=newest[0], pose=self.tracker.pose, sighting=self.tracker.seen, target=self.tracker.target,
            dimensions=car.sizes.tolist() if car else None,
            tires=car.wheels if car else 0, clear_front=clear(ahead), clear_rear=clear(behind)))))
        self.show(car, reason, stamp)

    def show(self, car, reason, stamp):
        if car is None:
            text = f'NOT FOUND: {reason}'
        else:
            text = (f'{"TRACKING" if car.wheels < 3 else "FOUND"} ahead {car.x:.3f} m, left {car.y:+.3f} m, angle {degrees(car.angle):+.2f} deg, '
                    f'line offset {car.side_offset * 1000:+.0f} mm, tires {car.wheels}, fit {car.rms * 1000:.0f} mm, '
                    f'track {car.track:.2f} m, wheelbase {car.wheelbase:.2f} m, tire {car.tire_length:.3f} x {car.tire_width:.3f} m')
            m = PoseStamped()
            m.header.frame_id, m.header.stamp = 'base_link', stamp
            m.pose.position.x, m.pose.position.y = car.x, car.y
            m.pose.orientation.z, m.pose.orientation.w = sin(car.angle / 2), cos(car.angle / 2)
            self.pose.publish(m)
        self.status.publish(String(data=text))
        self.markers.publish(self.draw(car, text, stamp))

    def draw(self, car, text, stamp):
        out = MarkerArray()

        def marker(name, kind, scale, colour, position=(0., 0., 0.), angle=0.):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'base_link', stamp
            m.ns, m.id, m.type = name, len(out.markers), kind
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, position)
            m.pose.orientation.z, m.pose.orientation.w = sin(angle / 2), cos(angle / 2)
            m.scale.x, m.scale.y, m.scale.z = map(float, scale)
            m.color.r, m.color.g, m.color.b = map(float, colour)
            m.color.a = .9
            out.markers.append(m)
            return m

        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        label = marker('status', Marker.TEXT_VIEW_FACING, (0, 0, .28), FOUND if car else (1., .45, .2), (0, 1.3, 1))
        label.text = 'NO CAR' if car is None else f'{car.x:.2f} m  {car.side_offset * 1000:+.0f} mm  {degrees(car.angle):+.1f} deg'
        if car is None:
            return out
        for k, (x, y) in enumerate(car.tires()):
            marker('tires', Marker.CUBE, (car.tire_length, car.tire_width, .08), FOUND, (x, y, .075),
                   car.angle + (car.far_steer if k < 2 else car.near_steer))
        along, side = np.array((cos(car.angle), sin(car.angle))), np.array((-sin(car.angle), cos(car.angle)))
        centre = np.array((car.x, car.y))

        def line(name, colour, points):
            m = marker(name, Marker.LINE_STRIP, (.05, 0, 0), colour)
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=.05) for p in points]

        # Body outline from typical overhangs; only for display
        a, b = along * (car.wheelbase / 2 + .9), side * (car.track / 2 + .1)
        line('body', (.6, .75, .9), [centre + a + b, centre + a - b, centre - a - b, centre - a + b, centre + a + b])
        line('centre line', (1., .85, .2), [centre - along * 5, centre + along * 2])
        marker('centre', Marker.SPHERE, (.15, .15, .15), (1., .85, .2), (*centre, .1))
        return out


def main():
    rclpy.init()
    try:
        rclpy.spin(TireDetector())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                # rclpy has already shut down


if __name__ == '__main__':
    main()
