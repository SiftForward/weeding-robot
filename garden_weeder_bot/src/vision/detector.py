import cv2
import serial
import time
from src.kinematics.ik_solver import InverseKinematicsSolver


def run_vision_loop():
    # Initialize Serial Bus
    ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
    time.sleep(2)  # Await bootloader handshake

    ik = InverseKinematicsSolver(l1=20.0, l2=15.0)

    # Mock parameters for camera-to-physical space tracking calibration
    px_to_cm_ratio = 0.12   # 1 pixel = 0.12 cm
    camera_offset_x = 5.0  # Camera position relative to arm base coordinate system

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print("[INFO] Target visual tracking routine active...")
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break

        # Place custom YOLO configuration context here
        # For mock demo purposes, assume an evaluation box is hardcoded
        # Replace box with real-time: results = model(frame)
        has_target = True
        if has_target:
            x_min, y_min, x_max, y_max = 280, 200, 360, 280

            # Formulate centroid bounding box location
            cx = x_min + (x_max - x_min) // 2
            cy = y_min + (y_max - y_min) // 2

            # Map pixel matrix values directly into dimensional workspace centimeters
            physical_x = (cx * px_to_cm_ratio) + camera_offset_x
            physical_y = (cy * px_to_cm_ratio)

            theta1, theta2 = ik.solve_planar_angles(physical_x, physical_y)

            if theta1 is not None:
                # Transmit structured telemetry string packet downstream to micro-bus
                packet = f"ARM:{theta1},{theta2}\n"
                ser.write(packet.encode('utf-8'))

        cv2.imshow('Robot Vision Core', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    run_vision_loop()
