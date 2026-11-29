"""Original live colour identifier (final report, section IV "Software").

Kept unchanged for reference. It classifies the pixel at the centre of the
frame using HSV thresholds. The same thresholds live on in
host/sortarm/colors.py, which is what the sorting pipeline uses.

Keys: press 'q' to quit.
"""
import cv2
import numpy as np


def get_color_name(b, g, r):
    colors = {
        "red": (0, 0, 255),
        "green": (0, 255, 0),
        "blue": (255, 0, 0),
        "yellow": (0, 255, 255),
        "orange": (0, 165, 255),
        "purple": (128, 0, 128),
        "pink": (203, 192, 255),
        "white": (255, 255, 255),
        "gray": (128, 128, 128),
        "black": (0, 0, 0)
    }

    hsv = cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0][0]
    h, s, v = hsv

    if v < 50:
        return "black"
    elif v > 200 and s < 40:
        return "white"
    elif s < 60:
        return "gray"
    elif h < 10 or h > 160:
        return "red"
    elif 10 <= h < 25:
        return "orange"
    elif 25 <= h < 35:
        return "yellow"
    elif 35 <= h < 85:
        return "green"
    elif 85 <= h < 125:
        return "blue"
    elif 125 <= h < 160:
        return "purple"
    else:
        return "unknown"


def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Error: Could not open camera.")
        return

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Error: Could not read frame.")
            break

        h, w, _ = frame.shape
        cx, cy = w//2, h//2

        b, g, r = map(int, frame[cy, cx])

        cv2.drawMarker(frame, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
        color_name = get_color_name(b, g, r)
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 60), (b, g, r), -1)
        frame = cv2.addWeighted(overlay, 0.7, frame, 0.3, 0)

        # Show color name and BGR values
        text = f"{color_name.upper()} ({b}, {g}, {r})"
        cv2.putText(frame, text, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,
255, 255), 2)

        cv2.imshow("Color Identifier", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
