import cv2
import numpy as np
from vision_choose import get_objects

data = np.load("camera_calib.npz")
K, dist = data["K"], data["dist"]
T = np.load("T_cam_to_base.npy")
tvec = np.array([0.037, 0.065, 0.383]) * (0.1125 / 0.11)
rvec = np.array([2.7299, 0.1837, -0.3329])
H = 0.05
R, _ = cv2.Rodrigues(rvec)
n = R[:, 2]


def pixel_to_base(u, v):
    pt = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, dist)[0, 0]
    d = np.array([pt[0], pt[1], 1.0])
    p_cam = (n @ tvec + H) / (n @ d) * d
    return (T @ np.append(p_cam, 1.0))[:3]


cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
found = get_objects(cap)
cap.release()
for obj in found:
    if obj[0] == "green" and obj[1] == "circle":
        print("tile in the arm's frame:", pixel_to_base(obj[2], obj[3]))
