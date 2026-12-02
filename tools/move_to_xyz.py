#!/usr/bin/env python3
# DRY RUN of pick and place A (left) -> B (right) with nothing in the gripper. Very slow.
# Poses are joint angles in degrees: pan, lift, elbow, wrist.
import os, time
from math import radians, atan2, cos, sin
from threading import Thread
import rclpy
from builtin_interfaces.msg import Duration
from pymoveit2 import MoveIt2
from pymoveit2.robots import phantomx_pincher as r
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HOME = [0, 0, 0, 0]
A_UP, A_DOWN = [35.45, 21.5, 55.7, 77.0], [35.45, 39.6, 57.8, 77.0]
B_UP, B_DOWN = [-37.55, 14.45, 65.0, 77.0], [-37.55, 33.7, 67.1, 77.0]
A_HIGH = [35.45, 21.5, 55.7, 77.0]
B_HIGH = [-37.55, 14.45, 65.0, 77.0]
OPEN, CLOSED = 0.0155, 0.0095   # head about 1.5 cm: close slightly past it
FINGERS = ["phantomx_pincher_gripper_finger1_joint", "phantomx_pincher_gripper_finger2_joint"]

rclpy.init()
node = Node("pick_place_dry_run")
m = MoveIt2(node=node, joint_names=r.joint_names(), base_link_name=r.base_link_name(),
            end_effector_name=r.end_effector_name(), group_name=r.MOVE_GROUP_ARM,
            callback_group=ReentrantCallbackGroup(), execute_via_moveit=True)
m.max_velocity = 0.1
m.max_acceleration = 0.1

import sys
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import Buffer, TransformListener

executor = MultiThreadedExecutor(2)
executor.add_node(node)
Thread(target=executor.spin, daemon=True).start()
buf = Buffer()
TransformListener(buf, node)
time.sleep(1.0)

x, y, z = [float(v) for v in sys.argv[1:4]]
yaw = atan2(y, x)                  # face along the line from the base to the target
pitch = radians(2.5)               # the small tilt we saw at A
quat = [cos(pitch / 2) * cos(yaw / 2), cos(pitch / 2) * sin(yaw / 2),
        -sin(pitch / 2) * cos(yaw / 2), sin(pitch / 2) * sin(yaw / 2)]
print("going to", x, y, z, flush=True)
m.move_to_pose(position=[x, y, z], quat_xyzw=quat,
               tolerance_position=0.005, tolerance_orientation=0.3)
m.wait_until_executed()
time.sleep(2.0)

t = buf.lookup_transform("phantomx_pincher_arm_base_link",
                         "phantomx_pincher_end_effector", rclpy.time.Time())
p = t.transform.translation
q = t.transform.rotation
print(f"orientation xyzw: {q.x:.3f} {q.y:.3f} {q.z:.3f} {q.w:.3f}", flush=True)
print(f"end effector in base frame: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} m", flush=True)
os._exit(0)
