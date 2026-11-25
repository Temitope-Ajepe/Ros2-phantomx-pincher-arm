import cv2
import os

os.makedirs("calib_images", exist_ok=True)

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

PATTERN = (9, 6)
n = 0

while True:
    ok, frame = cap.read()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, PATTERN)

    show = frame.copy()
    if found:
        cv2.drawChessboardCorners(show, PATTERN, corners, found)
    cv2.imshow("calib", show)

    key = cv2.waitKey(1)
    if key == ord("s") and found:
        cv2.imwrite(f"calib_images/img_{n:02d}.png", frame)
        n += 1
        print("saved", n)
    if key == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
