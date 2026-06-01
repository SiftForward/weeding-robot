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

  // Signal Pi that firmware is ready for commands
  Serial.println("READY");
}

void loop() {
  if (Serial.available() > 0) {
    String commandLine = Serial.readStringUntil('\n');
    commandLine.trim();

    if (commandLine.startsWith("ARM:")) {
      int commaIdx = commandLine.indexOf(',');
      float targetTheta1 = commandLine.substring(4, commaIdx).toFloat();
      float targetTheta2 = commandLine.substring(commaIdx + 1).toFloat();
      executeTargetSequence(targetTheta1, targetTheta2);

    } else if (commandLine.startsWith("DRIVE:")) {
      int commaIdx = commandLine.indexOf(',');
      int leftPWM  = commandLine.substring(6, commaIdx).toInt();
      int rightPWM = commandLine.substring(commaIdx + 1).toInt();
      analogWrite(pinLeftPWM,  constrain(leftPWM,  0, 255));
      analogWrite(pinRightPWM, constrain(rightPWM, 0, 255));

    } else if (commandLine == "PING") {
      Serial.println("READY");

    } else if (commandLine.startsWith("PUMP:")) {
      String state = commandLine.substring(5);
      digitalWrite(pinPump, state == "ON" ? HIGH : LOW);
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

  // 4. Return Arm to Home
  baseServo.write(90);
  elbowServo.write(90);

  // 5. Notify Pi that the sequence is complete and arm is retracting
  Serial.println("RETRACTING");
}
