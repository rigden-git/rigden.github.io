/*
  AUTONOMOUS CAMERA RC CAR - OBSTACLE AVOIDANCE
  Board: Arduino Uno

  Wokwi simulation:
  - Three HC-SR04 sensors measure front, left and right clearance.
  - Servo represents a pan mechanism for the optional camera mount.
  - MPU6050 monitors chassis tilt.
  - I2C LCD reports distance and status.
  - Six LEDs represent the L298N motor-driver control signals:
      ENA, IN1, IN2, IN3, IN4, ENB.
  - The physical car uses a real dual H-bridge driver and two DC gear motors.
  - A separate ESP32-CAM can provide the camera video feed; camera video
    is not simulated by Wokwi and is not used by this Uno sketch for decisions.

  Emergency stop: press the red E-STOP button (or press X in Wokwi).
*/

#include <Wire.h>
#include <Servo.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo cameraPan;

// Ultrasonic sensors
const byte FRONT_TRIG = 2;
const byte FRONT_ECHO = 3;
const byte LEFT_TRIG  = A0;
const byte LEFT_ECHO  = A1;
const byte RIGHT_TRIG = A2;
const byte RIGHT_ECHO = A3;

// Servo pans the camera mount (camera itself is an optional separate module)
const byte CAMERA_SERVO_PIN = 4;

// Physical L298N connections
const byte ENA = 5;  // Left motor speed (PWM)
const byte IN1 = 6;  // Left motor direction
const byte IN2 = 7;  // Left motor direction
const byte IN3 = 8;  // Right motor direction
const byte IN4 = 9;  // Right motor direction
const byte ENB = 10; // Right motor speed (PWM)

const byte BUZZER_PIN = 11;
const byte ESTOP_PIN  = 12;
const byte STATUS_LED = LED_BUILTIN;

// Obstacle thresholds (centimetres)
const int FRONT_SAFE_CM = 28;
const int SIDE_SAFE_CM  = 32;
const int SIDE_NEAR_CM  = 18;

// Movement settings
const int CRUISE_SPEED = 155;
const int TURN_SPEED   = 145;
const int SLOW_SPEED   = 105;
const float MAX_TILT_DEGREES = 38.0;

const byte MPU_ADDRESS = 0x68;
bool mpuReady = false;

enum CarState {
  STATE_FORWARD,
  STATE_STEER_LEFT,
  STATE_STEER_RIGHT,
  STATE_TURN_LEFT,
  STATE_TURN_RIGHT,
  STATE_BLOCKED,
  STATE_TILT_STOP,
  STATE_EMERGENCY_STOP
};

void writeMpuRegister(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool initialiseMpu() {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x6B); // Power management register
  Wire.write(0x00); // Wake the MPU6050
  if (Wire.endTransmission() != 0) return false;

  writeMpuRegister(0x1C, 0x00); // Accelerometer range: +/- 2g
  return true;
}

bool readTilt(float &rollDegrees, float &pitchDegrees) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B); // First accelerometer output register
  if (Wire.endTransmission(false) != 0) return false;

  byte received = Wire.requestFrom(MPU_ADDRESS, (byte)6);
  if (received != 6) return false;

  int16_t rawX = (Wire.read() << 8) | Wire.read();
  int16_t rawY = (Wire.read() << 8) | Wire.read();
  int16_t rawZ = (Wire.read() << 8) | Wire.read();

  float ax = rawX / 16384.0;
  float ay = rawY / 16384.0;
  float az = rawZ / 16384.0;

  rollDegrees = atan2(ay, az) * 180.0 / PI;
  pitchDegrees = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  return true;
}

long readDistanceCm(byte trigPin, byte echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // A timeout is treated as clear space at the sensor's maximum range.
  unsigned long duration = pulseIn(echoPin, HIGH, 22000UL);
  if (duration == 0) return 400;
  return duration / 58;
}

void setOneMotor(int speedValue, byte enablePin, byte inputA, byte inputB) {
  speedValue = constrain(speedValue, -255, 255);

  if (speedValue > 0) {
    digitalWrite(inputA, HIGH);
    digitalWrite(inputB, LOW);
  } else if (speedValue < 0) {
    digitalWrite(inputA, LOW);
    digitalWrite(inputB, HIGH);
  } else {
    digitalWrite(inputA, LOW);
    digitalWrite(inputB, LOW);
  }

  analogWrite(enablePin, abs(speedValue));
}

void driveMotors(int leftSpeed, int rightSpeed) {
  setOneMotor(leftSpeed, ENA, IN1, IN2);
  setOneMotor(rightSpeed, ENB, IN3, IN4);
}

void stopCar() {
  driveMotors(0, 0);
  digitalWrite(STATUS_LED, LOW);
}

void showMessage(const char *line1, const char *line2) {
  lcd.setCursor(0, 0);
  lcd.print("                ");
  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

void showDistances(long front, long left, long right) {
  lcd.setCursor(0, 0);
  lcd.print("F:");
  if (front < 100) lcd.print(' ');
  if (front < 10) lcd.print(' ');
  lcd.print(front);
  lcd.print(" L:");
  if (left < 100) lcd.print(' ');
  if (left < 10) lcd.print(' ');
  lcd.print(left);
  lcd.print("     ");

  lcd.setCursor(0, 1);
  lcd.print("R:");
  if (right < 100) lcd.print(' ');
  if (right < 10) lcd.print(' ');
  lcd.print(right);
  lcd.print(" AUTO      ");
}

void beepAlert(int frequency, int durationMs) {
  tone(BUZZER_PIN, frequency, durationMs);
}

void turnLeft() {
  driveMotors(-TURN_SPEED, TURN_SPEED);
  delay(420);
  stopCar();
}

void turnRight() {
  driveMotors(TURN_SPEED, -TURN_SPEED);
  delay(420);
  stopCar();
}

void setup() {
  Serial.begin(9600);

  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);
  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(STATUS_LED, OUTPUT);

  Wire.begin();
  lcd.init();
  lcd.backlight();

  cameraPan.attach(CAMERA_SERVO_PIN);
  cameraPan.write(90);

  mpuReady = initialiseMpu();
  stopCar();

  showMessage("AUTO RC CAR", mpuReady ? "Sensors ready" : "MPU6050 ERROR");
  Serial.println("Autonomous RC car controller ready.");
  Serial.println("Press the red E-STOP button (or X) to stop the motors.");
  delay(1200);
}

void loop() {
  // A held emergency-stop button prevents all motor movement.
  if (digitalRead(ESTOP_PIN) == LOW) {
    stopCar();
    cameraPan.write(90);
    showMessage("EMERGENCY STOP", "Release to resume");
    beepAlert(1800, 100);
    delay(180);
    return;
  }

  // If the tilt sensor is missing or unreadable, fail safe and stop.
  float roll = 0;
  float pitch = 0;
  if (!mpuReady || !readTilt(roll, pitch)) {
    stopCar();
    showMessage("SENSOR ERROR", "Check MPU6050");
    delay(250);
    return;
  }

  if (fabs(roll) > MAX_TILT_DEGREES || fabs(pitch) > MAX_TILT_DEGREES) {
    stopCar();
    showMessage("TILT DETECTED", "Motors stopped");
    beepAlert(1200, 180);
    Serial.println("TILT STOP: chassis angle exceeded limit.");
    delay(250);
    return;
  }

  long frontDistance = readDistanceCm(FRONT_TRIG, FRONT_ECHO);
  delay(60); // Allow the previous ultrasonic echo to settle.
  long leftDistance = readDistanceCm(LEFT_TRIG, LEFT_ECHO);
  delay(60); // Reduce cross-talk between ultrasonic sensors.
  long rightDistance = readDistanceCm(RIGHT_TRIG, RIGHT_ECHO);

  showDistances(frontDistance, leftDistance, rightDistance);

  if (frontDistance <= FRONT_SAFE_CM) {
    stopCar();
    beepAlert(1600, 120);
    Serial.println("Front obstacle detected. Comparing side clearances.");

    // Pan the optional camera mount toward the side with more space.
    bool leftIsClearer = leftDistance >= rightDistance;
    cameraPan.write(leftIsClearer ? 45 : 135);
    delay(350);

    if (leftDistance >= SIDE_SAFE_CM || rightDistance >= SIDE_SAFE_CM) {
      showMessage("OBSTACLE", leftIsClearer ? "TURNING LEFT" : "TURNING RIGHT");
      if (leftIsClearer) {
        turnLeft();
      } else {
        turnRight();
      }
      Serial.println(leftIsClearer ? "Turned left." : "Turned right.");
    } else {
      stopCar();
      showMessage("PATH BLOCKED", "Waiting safely");
      Serial.println("Both sides are too close. Remaining stopped.");
      delay(300);
    }

    cameraPan.write(90);
    delay(180);
    return;
  }

  // Keep a little clearance from side walls while moving forward.
  if (leftDistance < SIDE_NEAR_CM) {
    driveMotors(CRUISE_SPEED, SLOW_SPEED);
    showMessage("CLEAR AHEAD", "STEER RIGHT");
    Serial.println("Steering slightly right.");
  } else if (rightDistance < SIDE_NEAR_CM) {
    driveMotors(SLOW_SPEED, CRUISE_SPEED);
    showMessage("CLEAR AHEAD", "STEER LEFT");
    Serial.println("Steering slightly left.");
  } else {
    driveMotors(CRUISE_SPEED, CRUISE_SPEED);
    digitalWrite(STATUS_LED, HIGH);
    cameraPan.write(90);
    Serial.println("Path clear: moving forward.");
  }

  delay(100);
}