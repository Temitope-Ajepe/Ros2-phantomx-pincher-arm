import cv2
import numpy as np

data = np.load("camera_calib.npz")
K = data["K"]

tvec = np.array([0.037, 0.065, 0.383]) * (0.1125 / 0.11)    # marker size corrected to 11.25 cm
rvec = np.array([2.7299, 0.1837, -0.3329])  # marker orientation
H = 0.05                                    # tile top height above the marker plane, in m

R, _ = cv2.Rodrigues(rvec)    # turns the 3 numbers into a 3x3 rotation matrix
n = R[:, 2]                   # the arrow perpendicular to the table, pointing at the camera

print("n =", n)

dist = data["dist"]

def pixel_to_cam(u, v):
    pt = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, dist)[0, 0]
    d = np.array([pt[0], pt[1], 1.0])        # direction of the ray through the pixel
    t = (n @ tvec + H) / (n @ d)             # how far along the ray to hit the plane
    return t * d                             # the 3D point, in the camera's frame
    
PA = pixel_to_cam(1261, 699)    # tile at A, from today's detection
PB = pixel_to_cam(641, 586)     # tile at B
print("A in camera frame:", PA)
print("B in camera frame:", PB)
print("distance A-B:", np.linalg.norm(PA - PB))


A_BASE = np.array([0.136, 0.092, 0.011])
B_BASE = np.array([0.127, -0.108, 0.008])

def unit(v):
    return v / np.linalg.norm(v)

# camera frame: three perpendicular arrows (A->B direction, sideways, up)
u = (PB - PA) - ((PB - PA) @ n) * n      # A->B, with the vertical part removed
c1 = unit(u)
c3 = n
c2 = np.cross(c3, c1)

# arm frame: the same three arrows
v = B_BASE - A_BASE
v[2] = 0                                  # remove the vertical part
b1 = unit(v)
b3 = np.array([0.0, 0.0, 1.0])
b2 = np.cross(b3, b1)

R_cb = np.column_stack([b1, b2, b3]) @ np.column_stack([c1, c2, c3]).T   # the rotation
t_cb = A_BASE - R_cb @ PA                                                # the shift

T = np.eye(4)
T[:3, :3] = R_cb
T[:3, 3] = t_cb
np.save("T_cam_to_base.npy", T)
print("T =")
print(T)
print("A ->", R_cb @ PA + t_cb)
print("B ->", R_cb @ PB + t_cb)
