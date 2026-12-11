#!/usr/bin/env python3
"""Headless driver/monitor for the SVPLAN closed-loop demo.

Waits for the simulated lidar and odometry, publishes a goal on /goal_pose (stamped with the
lidar's sim time, because the A* node pairs cloud and goal with an ApproximateTime filter),
then follows the pipeline A* -> initial MINCO optimisation -> swept-volume SDF optimisation (GPU)
-> MPC tracking, and checks that the car reaches the goal.
Footprint check: the 8.07 x 2.73 m car rectangle (centred on car_base) is tested against the
drivable road rectangles hard-coded in route_planning/include/A_Star_Node.hpp (everything
outside the roads is an obstacle for the planner).
Prints '[demo] RESULT: PASS' or '[demo] RESULT: FAIL ...' and exits 0/1.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from astar_msgs.msg import AStarPathArray
from initial_optimized_msgs.msg import InitialOptimizedTrajectory
from sdf_optimized_msgs.msg import SDFOptimizedTrajectory

GOAL_X = float(os.environ.get('GOAL_X', '65.0'))
GOAL_Y = float(os.environ.get('GOAL_Y', '0.0'))
TIMEOUT = float(os.environ.get('DEMO_TIMEOUT', '900'))
GOAL_TOL = float(os.environ.get('GOAL_TOL', '1.0'))
MAX_ATTEMPTS = int(os.environ.get('MAX_ATTEMPTS', '10'))
CAR_L, CAR_W = 8.0665, 2.73

# (start, end, width) from A_Star_Node.hpp
ROADS = [((-45, -103.7), (-45, 104.2), 7.4), ((-15, -103.7), (-15, 104.2), 7.4),
         ((45, -103.7), (45, 104.2), 7.4), ((110, -103.7), (110, 104.2), 7.4),
         ((120, -103.7), (120, 104.2), 7.4),
         ((-41.3, -100), (116.3, -100), 8.4), ((-41.3, -45), (116.3, -45), 8.4),
         ((-41.3, 0), (116.3, 0), 8.4), ((-41.3, 45), (116.3, 45), 8.4),
         ((-41.3, 100), (116.3, 100), 8.4)]


def road_margin(px, py):
    """Signed distance of a point to the union of road rectangles (>0 inside)."""
    best = -1e9
    for (x1, y1), (x2, y2), w in ROADS:
        if x1 == x2:   # vertical road
            m = min(w / 2 - abs(px - x1), py - min(y1, y2), max(y1, y2) - py)
        else:          # horizontal road
            m = min(w / 2 - abs(py - y1), px - min(x1, x2), max(x1, x2) - px)
        best = max(best, m)
    return best


def footprint_margin(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    worst = 1e9
    for u in [i / 8.0 for i in range(-4, 5)]:
        for v in (-0.5, 0.5):
            for (a, b) in ((u * CAR_L, v * CAR_W), (v * CAR_L, u * CAR_W)):
                worst = min(worst, road_margin(x + c * a - s * b, y + s * a + c * b))
    return worst


class Monitor(Node):
    def __init__(self):
        super().__init__('svplan_demo_monitor')
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PointCloud2, '/gazebo_laser_controller/out', self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(AStarPathArray, '/A_Star_Planned_Path', self.on_astar, 10)
        self.create_subscription(InitialOptimizedTrajectory, '/Initial_Optimized_Trajectory',
                                 self.on_init, 10)
        self.create_subscription(SDFOptimizedTrajectory, '/SDF_opimization_trajectory',
                                 self.on_sdf, 10)
        self.odom = None
        self.cloud_stamp = None
        self.n_cloud = 0
        self.astar = self.init = self.sdf = None
        self.t_goal = None
        self.min_margin = 1e9
        self.path_len = 0.0
        self.last_xy = None

    def on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        v = m.twist.twist.linear
        self.odom = (p.x, p.y, yaw, math.hypot(v.x, v.y), m.header.stamp)
        if self.t_goal is not None:
            self.min_margin = min(self.min_margin, footprint_margin(p.x, p.y, yaw))
            if self.last_xy is not None:
                self.path_len += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
            self.last_xy = (p.x, p.y)

    def on_cloud(self, m):
        self.cloud_stamp = m.header.stamp
        self.n_cloud += 1

    def on_astar(self, m):
        if self.astar is None:
            self.astar = m
            print(f'[demo] A* path: {len(m.paths)} waypoints, {len(m.obstacle_points)} obstacle pts',
                  flush=True)

    def on_init(self, m):
        if self.init is None:
            self.init = m
            print(f'[demo] initial MINCO trajectory: {len(m.position)} points, '
                  f'T={sum(m.times):.2f} s', flush=True)

    def on_sdf(self, m):
        if self.sdf is None:
            print(f'[demo] swept-volume SDF-optimised trajectory: {len(m.position)} points, '
                  f'T={sum(m.times):.2f} s', flush=True)
        self.sdf = m

    def publish_goal(self):
        g = PoseStamped()
        g.header.frame_id = 'odom'
        g.header.stamp = self.cloud_stamp
        g.pose.position.x = GOAL_X
        g.pose.position.y = GOAL_Y
        g.pose.orientation.w = 1.0
        self.goal_pub.publish(g)


def main():
    rclpy.init()
    n = Monitor()
    t0 = time.time()

    def spin_for(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.05)

    # 1. wait for sensors and let the spawned car settle
    while (n.odom is None or n.n_cloud < 5) and time.time() - t0 < TIMEOUT:
        spin_for(1.0)
    if n.odom is None or n.n_cloud < 5:
        print('[demo] RESULT: FAIL (no odometry / lidar from Gazebo)', flush=True)
        return 1
    print(f'[demo] sim up after {time.time() - t0:.0f} s; car at ({n.odom[0]:.2f}, {n.odom[1]:.2f}), '
          f'yaw {math.degrees(n.odom[2]):.1f} deg; lidar clouds received: {n.n_cloud}', flush=True)
    spin_for(10.0)
    start = n.odom
    print(f'[demo] start ({start[0]:.2f}, {start[1]:.2f}) -> goal ({GOAL_X:.2f}, {GOAL_Y:.2f})',
          flush=True)

    # 2. send the goal; like re-clicking "2D Goal Pose" in RViz, resend it if the planner does not
    #    deliver a swept-volume-optimised trajectory (the LMBM optimisation can end with an error
    #    code, e.g. -1020 CONSECUTIVEFAIL, in which case route_planning publishes nothing)
    n.t_goal = time.time()
    attempts = 0
    while n.sdf is None and attempts < MAX_ATTEMPTS and time.time() - t0 < TIMEOUT:
        attempts += 1
        n.astar = n.init = None
        n.publish_goal()
        print(f'[demo] goal sent (attempt {attempts})', flush=True)
        spin_for(15.0)
    if n.sdf is None:
        print(f'[demo] RESULT: FAIL (no SDF-optimised trajectory after {attempts} goal attempts)',
              flush=True)
        return 1
    print(f'[demo] planning attempts needed: {attempts}', flush=True)

    # 3. wait for the car to reach the goal and stop
    reached_at = None
    last_print = 0
    while time.time() - t0 < TIMEOUT:
        spin_for(0.5)
        x, y, yaw, v, _ = n.odom
        d = math.hypot(x - GOAL_X, y - GOAL_Y)
        if time.time() - last_print > 15:
            last_print = time.time()
            print(f'[demo] t={time.time() - n.t_goal:5.0f} s pos ({x:7.2f}, {y:7.2f}) yaw '
                  f'{math.degrees(yaw):7.1f} v={v:.2f} dist_to_goal={d:.2f}', flush=True)
        if d < GOAL_TOL and v < 0.05:
            if reached_at is None:
                reached_at = time.time()
            elif time.time() - reached_at > 3:
                break
        else:
            reached_at = None

    x, y, yaw, v, _ = n.odom
    d = math.hypot(x - GOAL_X, y - GOAL_Y)
    print(f'[demo] final pos ({x:.2f}, {y:.2f}) yaw {math.degrees(yaw):.1f} deg, '
          f'goal error {d:.2f} m, driven {n.path_len:.1f} m, '
          f'min footprint-to-road-edge margin {n.min_margin:.2f} m', flush=True)
    stages = n.sdf is not None
    ok = stages and d < GOAL_TOL and n.min_margin > -0.3
    if ok:
        print('[demo] RESULT: PASS', flush=True)
    else:
        print(f'[demo] RESULT: FAIL (stages_ok={stages}, goal_error={d:.2f} m, '
              f'road_margin={n.min_margin:.2f} m)', flush=True)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
