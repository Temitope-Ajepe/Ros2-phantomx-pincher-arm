import cv2
import glob
import numpy as np

PATTERN = (9, 6)
objp = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2)

obj_points = []
img_points = []
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

for name in sorted(glob.glob("calib_images/*.png")):
    img = cv2.imread(name)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, PATTERN)
    if not found:
        print("no board in", name)
        continue
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    obj_points.append(objp)
    img_points.append(corners)

print("boards used:", len(obj_points))

size = gray.shape[::-1]
rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, size, None, None)
print("RMS error (pixels):", rms)
print("K =\n", K)
print("dist =", dist.ravel())
np.savez("camera_calib.npz", K=K, dist=dist, size=size)
