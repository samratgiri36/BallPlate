
import cv2
import numpy as np

# Open Sony camcorder through Elgato
camera = cv2.VideoCapture(1, cv2.CAP_DSHOW)

if not camera.isOpened():
    print("Camera could not be opened.")
    raise SystemExit

while True:
    success, frame = camera.read()

    if not success:
        print("Failed to capture image.")
        break

    # Convert camera image from BGR to HSV
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # Define yellow color range
    lower_yellow = np.array([20, 100, 100])
    upper_yellow = np.array([35, 255, 255])

    # Identify yellow pixels
    mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

    # Find outlines of yellow objects
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    if contours:
        # Find the largest yellow object
        largest = max(contours, key=cv2.contourArea)

        if cv2.contourArea(largest) > 500:
            # Find circle around the object
            (x, y), radius = cv2.minEnclosingCircle(largest)

            x = int(x)
            y = int(y)
            radius = int(radius)

            # Draw circle and center point
            cv2.circle(frame, (x, y), radius, (0, 255, 0), 2)
            cv2.circle(frame, (x, y), 5, (0, 0, 255), -1)

            # Display ball coordinates
            cv2.putText(
                frame,
                f"X: {x}  Y: {y}",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                1,
                (255, 255, 255),
                2
            )

    cv2.imshow("Ball Tracking", frame)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

camera.release()
cv2.destroyAllWindows()
