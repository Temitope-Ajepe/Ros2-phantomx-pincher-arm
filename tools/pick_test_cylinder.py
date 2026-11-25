#!/usr/bin/env python3
# DRY RUN of pick and place A (left) -> B (right) with nothing in the gripper. Very slow.
# Poses are joint angles in degrees: pan, lift, elbow, wrist.
import os, time
from math import radians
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
pub = node.create_publisher(JointTrajectory, "/gripper_trajectory_controller/joint_trajectory", 10)
ex = rclpy.executors.MultiThreadedExecutor(2)
ex.add_node(node)
Thread(target=ex.spin, daemon=True).start()
time.sleep(2.0)


def arm(name, deg):
    print(name, deg, flush=True)
    m.move_to_configuration([radians(d) for d in deg])
    m.wait_until_executed()
    time.sleep(1.0)


def gripper(name, opening):
    print("gripper", name, flush=True)
    point = JointTrajectoryPoint(positions=[opening, opening], time_from_start=Duration(sec=3))
    pub.publish(JointTrajectory(joint_names=FINGERS, points=[point]))
    time.sleep(4.5)


gripper("open", OPEN)
arm("high at A", A_HIGH)
input("Place the cylinder under the open pads at A (hands away from the joints), then press Enter: ")
pan = A_HIGH[0]
while True:
    s = input("Pan correction in degrees (for example -0.5 or 0.5), or just Enter to go down: ")
    if s == "":
        break
    pan += float(s)
    arm("adjust at A", [pan] + A_HIGH[1:])
print("final pan for A:", pan, flush=True)
A_DOWN = [pan] + A_DOWN[1:]
arm("down at A", A_DOWN)
gripper("close", CLOSED)
arm("high at A", A_HIGH)
arm("high at B", B_HIGH)
pan_b = B_HIGH[0]
reach = 0.0
while True:
    s = input("B: p<deg> pan, r<cm> reach (e.g. p-0.5 or r0.5), Enter to go down: ")
    if s == "":
        break
    if s[0] == "p":
        pan_b += float(s[1:])
    elif s[0] == "r":
        reach += float(s[1:])
    arm("adjust at B", [pan_b, B_HIGH[1] + 5.0 * reach, B_HIGH[2] - 6.6 * reach, B_HIGH[3]])
print("final B: pan", pan_b, "reach", reach, flush=True)
B_DOWN = [pan_b, B_DOWN[1] + 4.2 * reach, B_DOWN[2] - 6.6 * reach, B_DOWN[3]]
B_HIGH = [pan_b, B_HIGH[1] + 5.0 * reach, B_HIGH[2] - 6.6 * reach, B_HIGH[3]]
arm("down at B", B_DOWN)
gripper("open", OPEN)
time.sleep(2.0)
arm("high at B", B_HIGH)
arm("high at A", A_HIGH)
arm("centre", [0, 26.0, 82.0, 63.9])
m.max_velocity = 0.05
m.max_acceleration = 0.05
arm("home", HOME)
print("finished", flush=True)
os._exit(0)
