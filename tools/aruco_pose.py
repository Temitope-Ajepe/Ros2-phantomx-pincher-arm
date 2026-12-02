import cv2
import numpy as np

data = np.load("camera_calib.npz")
K, dist = data["K"], data["dist"]
MARKER = 0.11   # side of the black square, in metres

aruco = cv2.aruco
dictionary = aruco.Dictionary_get(aruco.DICT_4X4_50)
params = aruco.DetectorParameters_create()

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

while True:
    ok, frame = cap.read()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)

    if ids is not None:
        aruco.drawDetectedMarkers(frame, corners, ids)
        rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(corners, MARKER, K, dist)
        for i in range(len(ids)):
            cv2.drawFrameAxes(frame, K, dist, rvecs[i], tvecs[i], MARKER / 2)
            x, y, z = tvecs[i][0]
            print(f"id {ids[i][0]}: x={x:.3f} y={y:.3f} z={z:.3f} m")
            print("rvec:", rvecs[i][0])

    cv2.imshow("aruco", frame)
    if cv2.waitKey(1) == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
