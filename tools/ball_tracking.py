import cv2
import numpy as np
import serial

# UART communication
ser = serial.Serial("COM5", 115200, timeout=1)

# Camera setup
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

print("Camera opened:", cap.isOpened(), flush=True)
print("Camera initialization finished", flush=True)

# Ball smoothing
smooth_x = None
smooth_y = None
alpha = 0.25

# Platform calibration
corners = []
square_size = 400

destination = np.float32([
    [0, 0],
    [399, 0],
    [399, 399],
    [0, 399]
])

# Select platform corners
def select_corner(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        if len(corners) < 4:
            corners.append((x, y))
            print("Corner", len(corners), ":", x, y)

if not cap.isOpened():
    print("Camera could not be opened.")
    ser.close()
    exit()

cv2.namedWindow("Ball Tracking")
cv2.setMouseCallback("Ball Tracking", select_corner)

while True:

    ret, frame = cap.read()

    if not ret:
        break

    # Prepare image for color detection
    blurred = cv2.GaussianBlur(frame, (7, 7), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    # Updated orange golf ball color range
    lower_orange = np.array([5, 150, 80])
    upper_orange = np.array([25, 255, 255])

    mask = cv2.inRange(hsv, lower_orange, upper_orange)

    # Restrict detection to the calibrated platform
    if len(corners) == 4:

        platform_mask = np.zeros_like(mask)

        cv2.fillPoly(
            platform_mask,
            [np.int32(corners)],
            255
        )

        mask = cv2.bitwise_and(mask, platform_mask)

    # Remove unwanted noise
    kernel = np.ones((5, 5), np.uint8)

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    # Ensure detection stays inside the platform
    if len(corners) == 4:
        mask = cv2.bitwise_and(mask, platform_mask)

    # Find possible ball contours
    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    best_ball = None
    best_area = 0

    for contour in contours:

        area = cv2.contourArea(contour)

        # Reject small objects
        if area < 300:
            continue

        perimeter = cv2.arcLength(contour, True)

        if perimeter == 0:
            continue

        circularity = 4 * np.pi * area / (perimeter ** 2)

        if circularity < 0.55:
            continue

        if area > best_area:
            best_area = area
            best_ball = contour

    # Detect and track the ball
    if best_ball is not None:

        (x, y), radius = cv2.minEnclosingCircle(best_ball)

        if smooth_x is None:
            smooth_x = x
            smooth_y = y

        else:
            smooth_x = alpha * x + (1 - alpha) * smooth_x
            smooth_y = alpha * y + (1 - alpha) * smooth_y

        x = int(smooth_x)
        y = int(smooth_y)
        radius = int(radius)

        cv2.circle(frame, (x, y), radius, (0, 255, 0), 2)
        cv2.circle(frame, (x, y), 4, (0, 0, 255), -1)

    else:

        smooth_x = None
        smooth_y = None

        cv2.putText(
            frame, "Ball not detected",
            (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 0, 255), 2
        )

    # Display selected corners
    for i, corner in enumerate(corners):

        cv2.circle(frame, corner, 5, (255, 0, 0), -1)

        cv2.putText(
            frame, str(i + 1), corner,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (255, 0, 0), 2
        )

    # Create calibrated tracking grid
    if len(corners) == 4:

        source = np.float32(corners)

        matrix = cv2.getPerspectiveTransform(
            source, destination
        )

        corrected = cv2.warpPerspective(
            frame, matrix, (square_size, square_size)
        )

        center = square_size // 2

        # Draw platform outline
        cv2.polylines(
            frame, [np.int32(corners)],
            True, (255, 0, 0), 2
        )

        # Draw grid lines every 40 pixels
        for i in range(40, square_size, 40):

            cv2.line(
                corrected, (i, 0), (i, 399),
                (100, 100, 100), 1
            )

            cv2.line(
                corrected, (0, i), (399, i),
                (100, 100, 100), 1
            )

        # Draw X and Y axes
        cv2.line(
            corrected, (0, center), (399, center),
            (255, 255, 255), 1
        )

        cv2.line(
            corrected, (center, 0), (center, 399),
            (255, 255, 255), 1
        )

        # Mark center
        cv2.circle(
            corrected, (center, center),
            5, (0, 0, 255), -1
        )

        # Convert ball position into calibrated coordinates
        if best_ball is not None:

            ball_point = np.array(
                [[[smooth_x, smooth_y]]],
                dtype=np.float32
            )

            transformed = cv2.perspectiveTransform(
                ball_point, matrix
            )

            ball_x = float(transformed[0][0][0])
            ball_y = float(transformed[0][0][1])

            # Check if ball is inside the platform
            if 0 <= ball_x < square_size and 0 <= ball_y < square_size:

                error_x = (ball_x - center) * 100 / square_size
                error_y = (center - ball_y) * 100 / square_size

                message = f"X:{error_x:.2f},Y:{error_y:.2f}"

                # Send coordinates to STM32
                uart_message = f"X:{round(error_x)},Y:{round(error_y)}\n"
                ser.write(uart_message.encode())

                #print(message)

                cv2.circle(
                    corrected,
                    (int(ball_x), int(ball_y)),
                    6, (0, 255, 0), -1
                )

                cv2.putText(
                    corrected, message,
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 0), 2
                )

            else:
                smooth_x = None
                smooth_y = None

                cv2.putText(
                    corrected, "Ball outside platform",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 0, 255), 2
                )

        cv2.imshow("Calibrated Grid", corrected)

    # Display camera and color mask
    cv2.imshow("Ball Tracking", frame)
    cv2.imshow("Mask", mask)

    key = cv2.waitKey(1) & 0xFF

    # Press R to reset calibration
    if key == ord("r"):
        corners.clear()
        smooth_x = None
        smooth_y = None
        print("Calibration reset")

    # Press Q to quit
    if key == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
ser.close()