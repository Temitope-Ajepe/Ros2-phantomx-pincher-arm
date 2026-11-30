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
A_UP, A_DOWN = [34.45, 21.5, 55.7, 77.0], [34.45, 46.1, 58.7, 77.0]
B_UP, B_DOWN = [-40.45, 23.45, 53.12, 77.0], [-40.45, 48.5, 56.3, 77.0]
OPEN, CLOSED = 0.0155, 0.0113  # head about 1.5 cm: close slightly past it
A_MID, B_MID = [34.45, 41.5, 58.0, 77.0], [-40.45, 41.5, 55.2, 77.0]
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
    for attempt in range(3):
        m.move_to_configuration([radians(d) for d in deg])
        ok = m.wait_until_executed()
        if ok is None or ok:
            break
        print("move failed, trying again", flush=True)
        time.sleep(1.0)
    time.sleep(1.0)


def gripper(name, opening):
    print("gripper", name, flush=True)
    point = JointTrajectoryPoint(positions=[opening, opening], time_from_start=Duration(sec=3))
    pub.publish(JointTrajectory(joint_names=FINGERS, points=[point]))
    time.sleep(4.5)

def a_to_b():
    gripper("open", OPEN)
    arm("hover A", A_UP)
    arm("above A", A_MID)
    arm("down at A", A_DOWN)
    gripper("close soft", 0.0135)
    gripper("close", CLOSED)
    arm("above A", A_MID)
    arm("up at A", A_UP)
    arm("hover B", B_UP)
    arm("above B", B_MID)
    arm("down at B", B_DOWN)
    gripper("open", OPEN)
    arm("above B", B_MID)
    arm("up at B", B_UP)
    arm("home", HOME)
    
    
    
def b_to_a():
    gripper("open", OPEN)
    arm("hover B", B_UP)
    arm("above B", B_MID)
    arm("down at B", B_DOWN)
    gripper("close soft", 0.0135)
    gripper("close", CLOSED)
    arm("above B", B_MID)
    arm("up at B", B_UP)
    arm("hover A", A_UP)
    arm("above A", A_MID)
    arm("down at A", A_DOWN)
    gripper("open", OPEN)
    arm("above A", A_MID)
    arm("up at A", A_UP)
    arm("home", HOME)


import cv2
from vision_choose import get_objects, where_is_target


def look():
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    found = get_objects(cap)
    cap.release()
    return where_is_target(found)


target = look()
print("target at:", target, flush=True)
if target == "A":
    a_to_b()
elif target == "B":
    b_to_a()
else:
    print("no green circle on A or B, nothing to do", flush=True)
print("finished", flush=True)
os._exit(0)
