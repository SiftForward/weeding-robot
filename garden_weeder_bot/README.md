# Vision-Guided Spot-Spraying Tracked Weeding Robot

Autonomous weeding robot that uses a Raspberry Pi 5 + YOLO for weed detection and an Arduino Nano ESP32 for real-time actuator control.

## Architecture

```
Raspberry Pi 5  ──USB-C Serial (115200 baud)──►  Arduino Nano ESP32
  OpenCV / YOLO                                    IBT-2 motor drivers
  IK solver                                        Arm servos (D6, D7)
  serial_tx                                        Pump relay (D5)
```

## Quick Start

```bash
pip install -r requirements.txt
python -m src.vision.detector
```

Flash `firmware/controller/controller.ino` to the Arduino Nano ESP32 via the Arduino IDE (board: *Arduino Nano ESP32*).

## Configuration

Edit `config.yaml` to adjust arm link lengths, camera calibration, serial port, and model weights.
