import cv2
import numpy as np

S = 0.5   # show the image at half size so it fits on the screen
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
frame = None

def on_click(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN and frame is not None:
        X, Y = int(x / S), int(y / S)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        patch = hsv[max(Y - 3, 0):Y + 4, max(X - 3, 0):X + 4].reshape(-1, 3)
        print("pixel", X, Y, "HSV", patch.mean(axis=0).astype(int))

cv2.namedWindow("pick")
cv2.setMouseCallback("pick", on_click)

while True:
    ok, frame = cap.read()
    cv2.imshow("pick", cv2.resize(frame, None, fx=S, fy=S))
    if cv2.waitKey(1) == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
