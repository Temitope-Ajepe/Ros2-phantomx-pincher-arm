import cv2
import numpy as np

S = 0.5
RANGES = {
    "blue":  ((105, 100, 90), (125, 255, 255)),
    "green": ((75, 100, 90),  (95, 255, 255)),
    "red":   ((160, 100, 90), (179, 255, 255)),
}
MIN_AREA = 1500

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

A_PIX = (1271, 699)
B_PIX = (654, 608)
R = 80   # how close to a spot, in pixels

def where(cx, cy):
    if (cx - A_PIX[0]) ** 2 + (cy - A_PIX[1]) ** 2 < R ** 2:
        return "A"
    if (cx - B_PIX[0]) ** 2 + (cy - B_PIX[1]) ** 2 < R ** 2:
        return "B"
    return "plate"
    
while True:
    ok, frame = cap.read()
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    found = []

    for name, (lo, hi) in RANGES.items():
        mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < MIN_AREA:
                continue
            hull = cv2.convexHull(c)
            hull_area = cv2.contourArea(hull)
            rect = cv2.minAreaRect(hull)
            fill = hull_area / (rect[1][0] * rect[1][1])
            shape = "circle" if fill < 0.86 else "square"
            M = cv2.moments(c)
            cx, cy = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
            found.append((name, shape, cx, cy, where(cx, cy), int(area), round(fill, 2)))
            cv2.drawContours(frame, [c], -1, (255, 255, 255), 2)
            cv2.circle(frame, (cx, cy), 6, (255, 255, 255), -1)
            cv2.putText(frame, name + " " + shape, (cx + 10, cy),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)

    cv2.imshow("detect", cv2.resize(frame, None, fx=S, fy=S))
    key = cv2.waitKey(1)
    if key == ord("p"):
        for f in found:
            print(f)
    if key == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
