# Vision-Guided Spot-Spraying Tracked Weeding Robot

This document contains the complete technical specification, system architecture, hardware mappings, and mathematical baselines for building an autonomous, vision-guided weeding robot capable of navigating uneven terrain and loose wood chips.

## 1. Project Directory Architecture

Provide this tree to Claude Code to initialize the workspace directory structure:

```text
garden_weeder_bot/
├── README.md
├── requirements.txt
├── config.yaml
├── src/
│   ├── __init__.py
│   ├── vision/
│   │   ├── __init__.py
│   │   ├── detector.py          # YOLO inference and frame capture
│   │   └── calibrator.py        # Pixel-to-centimeter coordinate mapping
│   ├── kinematics/
│   │   ├── __init__.py
│   │   └── ik_solver.py         # 2-DOF planar arm inverse kinematics
│   └── communication/
│       ├── __init__.py
│       └── serial_tx.py         # Hardware serial packets to Arduino
└── firmware/
    └── controller/
        └── controller.ino       # Arduino Nano ESP32 real-time firmware
```

---

## 2. Hardware Topology & Pin Mapping

### Dual-Controller Communication
* **High-Level Processor:** Raspberry Pi 5 (Runs Python, OpenCV, YOLO inference).
* **Low-Level Controller:** Arduino Nano ESP32 (Handles real-time hardware execution).
* **Interface Link:** USB-C Serial Cable running at `115200` baud.

### Arduino Nano ESP32 Pin Allocation
```text
┌───────────────────────┬────────────┬────────────────────────────────────────┐
│ Peripheral Component  │ Arduino Pin│ Electrical Configuration                │
├───────────────────────┼────────────┼────────────────────────────────────────┤
│ Left IBT-2 Motor Driver│ D2         │ Left Enable (LEN / REN tied high)      │
│ Left IBT-2 Motor Driver│ D3         │ Left PWM Speed Control                 │
│ Right IBT-2 Motor Driver│ D4        │ Right PWM Speed Control                │
│ 12V Fluid Pump Relay   │ D5         │ FQP30N06L Logic MOSFET Gate Output     │
│ Arm Base Servo         │ D6         │ PWM Servo Signal (Theta 1)             │
│ Arm Elbow Servo        │ D7         │ PWM Servo Signal (Theta 2)             │
└───────────────────────┴────────────┴────────────────────────────────────────┘
```

---

## 3. High-Level Processing Code (Raspberry Pi 5)

### `src/kinematics/ik_solver.py`
```python
import math
from typing import Tuple, Optional

class InverseKinematicsSolver:
    def __init__(self, l1: float = 20.0, l2: float = 15.0):
        """
        Manages coordinate translation for a 2-DOF planar robot arm.
        Lengths l1 and l2 are specified in centimeters.
        """
        self.l1 = l1
        self.l2 = l2

    def solve_planar_angles(self, x: float, y: float) -> Tuple[Optional[float], Optional[float]]:
        """
        Calculates required base (theta1) and elbow (theta2) angles in degrees.
        Returns (None, None) if target is outside physical workspace boundary.
        """
        target_dist = math.sqrt(x**2 + y**2)
        if target_dist > (self.l1 + self.l2) or target_dist < abs(self.l1 - self.l2):
            return None, None

        # Calculate Theta 2 (Elbow Joint) via Law of Cosines
        cos_theta2 = (x**2 + y**2 - self.l1**2 - self.l2**2) / (2 * self.l1 * self.l2)
        cos_theta2 = max(-1.0, min(1.0, cos_theta2)) # Numerical stability bound
        
        theta2_rad = math.acos(cos_theta2)
        theta2_deg = math.degrees(theta2_rad)

        # Calculate Theta 1 (Base Joint)
        theta1_rad = math.arctan2(y, x) - math.arctan2(
            self.l2 * math.sin(theta2_rad), 
            self.l1 + self.l2 * math.cos(theta2_rad)
        )
        theta1_deg = math.degrees(theta1_rad)

        return round(theta1_deg, 2), round(theta2_deg, 2)
```

### `src/vision/detector.py`
```python
import cv2
import serial
import time
from src.kinematics.ik_solver import InverseKinematicsSolver

def run_vision_loop():
    # Initialize Serial Bus
    ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
    time.sleep(2) # Await bootloader handshake
    
    ik = InverseKinematicsSolver(l1=20.0, l2=15.0)
    
    # Mock parameters for camera-to-physical space tracking calibration
    px_to_cm_ratio = 0.12  # 1 pixel = 0.12 cm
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
```

---

## 4. Low-Level Control Firmware (Arduino Nano ESP32)

### `firmware/controller/controller.ino`
```cpp
#include <Servo.h>

// PIN CONFIGURATIONS
const int pinLeftEN   = 2;
const int pinLeftPWM  = 3;
const int pinRightPWM = 4;
const int pinPump     = 5;
const int pinBase     = 6;
const int pinElbow    = 7;

Servo baseServo;
Servo elbowServo;

void setup() {
  Serial.begin(115200);
  
  // Configure Drivetrain Logic Gates
  pinMode(pinLeftEN, OUTPUT);
  pinMode(pinLeftPWM, OUTPUT);
  pinMode(pinRightPWM, OUTPUT);
  digitalWrite(pinLeftEN, HIGH); // Enable H-bridge logic lanes
  
  // Configure Solid State Liquid Delivery Switch
  pinMode(pinPump, OUTPUT);
  digitalWrite(pinPump, LOW);
  
  // Attach PWM Servo Linkages
  baseServo.attach(pinBase);
  elbowServo.attach(pinElbow);
  
  // Zero System Positions
  baseServo.write(90);
  elbowServo.write(90);
}

void loop() {
  if (Serial.available() > 0) {
    String commandLine = Serial.readStringUntil('\n');
    commandLine.trim();
    
    if (commandLine.startsWith("ARM:")) {
      int commaIndex = commandLine.indexOf(',');
      float targetTheta1 = commandLine.substring(4, commaIndex).toFloat();
      float targetTheta2 = commandLine.substring(commaIndex + 1).toFloat();
      
      executeTargetSequence(targetTheta1, targetTheta2);
    }
  }
}

void executeTargetSequence(float t1, float t2) {
  // 1. Halt Drivetrain Progress
  analogWrite(pinLeftPWM, 0);
  analogWrite(pinRightPWM, 0);
  delay(200);
  
  // 2. Drive Arm Kinematics to Calculated Joint Positions
  baseServo.write(constrain((int)t1, 0, 180));
  elbowServo.write(constrain((int)t2, 0, 180));
  delay(800); // Allow physical linkage positioning time buffer
  
  // 3. Initiate Micro-dose Chemical Discharging Pulse
  digitalWrite(pinPump, HIGH);
  delay(250); // Fluid sizing delivery parameter: ~1.67mL target drop
  digitalWrite(pinPump, LOW);
  delay(1000); // Fluid dissipation cool-down
  
  // 4. Return Arm to Home and Resume Patrol Trace
  baseServo.write(90);
  elbowServo.write(90);
}
```

---

## 5. System Deployment Requirements

### `requirements.txt`
```text
numpy>=1.24.0
opencv-python>=4.8.0
ultralytics>=8.0.0
pyserial>=3.5
pyyaml>=6.0
```
