"""Original circle-detection + CSV logging prototype (progress report, 13/09/2025).

Transcribed from the screenshot in the progress report and kept here unchanged
for reference. The maintained version of this pipeline is the `sortarm`
package (host/sortarm), which also:

* averages a patch of pixels instead of sampling one pixel,
* works at any camera resolution (this script assumes 640x480),
* passes int coordinates to cv2.circle (newer OpenCV rejects numpy.uint16),
* debounces detections and sends 'R' / 'G' / 'B' to the Arduino.

Keys: press 'w' to quit.
"""
import cv2
import numpy as np
import time


def main():
    cap = cv2.VideoCapture(0)  # Capture video from camera
    if not cap.isOpened():
        print("Error: Could not open camera.")
        return

    prev_time = time.time()
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Error: Could not read frame.")
            break
        # data = {
        #     "time":[],
        #     "centre_x":[],
        #     "centre_y": [],
        #     "Radius":[],
        #     "Colour":[],
        # }
        new_data = []

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.medianBlur(gray, 5)

        circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, minDist=100,
                                   param1=100, param2=60, minRadius=10, maxRadius=200)

        if circles is not None:
            with open('Circle_log.csv', 'a') as file:
                circles = np.uint16(np.around(circles))
                for i in circles[0, :]:
                    center = (i[0], i[1])
                    radius = i[2]
                    if i[0] >= 640 or i[1] >= 480: continue
                    color = frame[i[1], i[0]].tolist()
                    cv2.circle(frame, center, radius, (0, 255, 0), 2)  # Draw circle
                    cv2.circle(frame, center, 2, (0, 0, 255), 3)  # Draw center
                    color_text = f'Color: {color}'
                    cv2.putText(frame, color_text, (i[0] - 50, i[1] - 50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
                    new_data = [time.strftime("%H:%M:%S"), str(center[0]), str(center[1]), str(radius), '/'.join([str(x) for x in color])]
                    # print(new_data)
                    print(', '.join(new_data), file=file)

        # Calculate FPS
        current_time = time.time()
        fps = 1 / (current_time - prev_time)
        prev_time = current_time
        fps_text = f'FPS: {fps:.2f}'
        cv2.putText(frame, fps_text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2, cv2.LINE_AA)

        cv2.imshow('Circle Detection', frame)

        if cv2.waitKey(1) & 0xFF == ord('w'):
            print("User terminated operation.")
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
