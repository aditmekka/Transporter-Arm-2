#include <Arduino.h>
#include <Servo.h>

// ---------------------------------------------------------------------------
// Transporter Arm controller
//   - Arduino Uno + L298P Motor Shield (differential drive)
//   - 4 arm servos: pan, tilt 1 (shoulder), tilt 2 (forearm), gripper
//   - HC-05 on the hardware UART (pins 0/1), 9600 8N1, single-char commands
//   - USB Serial Monitor shares that UART: telemetry and RX debug go to both
//   Command reference: RemoteAppAPI.md
// ---------------------------------------------------------------------------

// --- HC-05 Bluetooth -------------------------------------------------------
// HC-05 TXD -> D0 (RX), HC-05 RXD -> D1 (TX, via 1k/2k divider).
// Disconnect HC-05 TXD from D0 while uploading over USB.
const long HC05_BAUD = 9600;

// Echo every received byte to the UART (Serial Monitor + app) when true.
const bool RX_DEBUG = true;

// --- L298P shield ----------------------------------------------------------
// Channel A (left):  DIR = D12, PWM = D10.   Channel B (right): DIR = D13, PWM = D11.
const uint8_t LEFT_DIR_PIN   = 12;
const uint8_t LEFT_PWM_PIN   = 10;  // PWMA
const uint8_t RIGHT_DIR_PIN  = 13;
const uint8_t RIGHT_PWM_PIN  = 11;  // PWMB

// Flip these if a motor spins the wrong way relative to the command.
const bool LEFT_INVERTED  = false;
const bool RIGHT_INVERTED = false;

// Note: the Servo library owns Timer1 on the Uno, which kills analogWrite() on
// pins 9 and 10. PWMA is on pin 10, so the left motor only does full speed or
// off (see applyMotor); PWMB on pin 11 still has real PWM.
const uint8_t DRIVE_SPEED = 255;
const uint8_t TURN_SPEED  = 255;

// --- Arm servos ------------------------------------------------------------
// Pins 10-13 belong to the shield; 0/1 are the UART.
// Servos must be powered from an external 5-6V supply with a shared GND.
const uint8_t PAN_PIN     = A4;
const uint8_t TILT1_PIN   = A1;
const uint8_t TILT2_PIN   = A2;
const uint8_t GRIPPER_PIN = A5;

const int STEP_DEG           = 4;
const int GRIPPER_OPEN_DEG   = 180;
const int GRIPPER_CLOSE_DEG  = 100;
const int PAN_HOME_DEG       = 90;
const int TILT1_HOME_DEG     = 90;
const int TILT2_HOME_DEG     = 90;

// Mechanical limits per axis (keep the arm from driving into itself).
const int PAN_MIN_DEG   = 0,  PAN_MAX_DEG   = 180;
const int TILT1_MIN_DEG = 30, TILT1_MAX_DEG = 150;
const int TILT2_MIN_DEG = 30, TILT2_MAX_DEG = 150;

// --- Telemetry (RoverLink Serial Monitor, newline-terminated) --------------
const bool TELEMETRY_ENABLED        = true;
const unsigned long TELEMETRY_MIN_MS = 250;

// ---------------------------------------------------------------------------

Servo servoPan;
Servo servoTilt1;
Servo servoTilt2;
Servo servoGripper;

enum DriveMode : uint8_t { DRIVE_STOP, DRIVE_FWD, DRIVE_BACK, DRIVE_LEFT, DRIVE_RIGHT };

DriveMode driveMode = DRIVE_STOP;
int panAngle       = PAN_HOME_DEG;
int tilt1Angle     = TILT1_HOME_DEG;
int tilt2Angle     = TILT2_HOME_DEG;
int gripperAngle   = GRIPPER_OPEN_DEG;

unsigned long lastTelemetryMs = 0;
bool telemetryDirty = true;

void applyMotor(uint8_t dirPin, uint8_t pwmPin, bool inverted, int speed) {
  int mag = constrain(abs(speed), 0, 255);
  if (mag == 0) {
    digitalWrite(dirPin, LOW);
    digitalWrite(pwmPin, LOW);
    return;
  }
  bool forward = speed > 0;
  if (inverted) forward = !forward;
  digitalWrite(dirPin, forward ? HIGH : LOW);
  if (pwmPin == LEFT_PWM_PIN) {
    // Servo takes Timer1, so analogWrite(10, ...) does nothing: full on/off.
    digitalWrite(pwmPin, HIGH);
  } else {
    analogWrite(pwmPin, mag);
  }
}

void setDrive(DriveMode mode) {
  int left = 0;
  int right = 0;
  switch (mode) {
    case DRIVE_FWD:   left =  DRIVE_SPEED; right =  DRIVE_SPEED; break;
    case DRIVE_BACK:  left = -DRIVE_SPEED; right = -DRIVE_SPEED; break;
    // Channels are wired mirror-image, so pivot signs are swapped relative to
    // the geometry: LEFT = left wheel forward + right wheel back.
    case DRIVE_LEFT:  left =  TURN_SPEED;  right = -TURN_SPEED;  break;
    case DRIVE_RIGHT: left = -TURN_SPEED;  right =  TURN_SPEED;  break;
    case DRIVE_STOP:
    default:          left = 0;            right = 0;            break;
  }
  applyMotor(LEFT_DIR_PIN, LEFT_PWM_PIN, LEFT_INVERTED, left);
  applyMotor(RIGHT_DIR_PIN, RIGHT_PWM_PIN, RIGHT_INVERTED, right);

  if (mode != driveMode) {
    driveMode = mode;
    telemetryDirty = true;
  }
}

void stepAxis(Servo &servo, int &angle, int delta, int minDeg, int maxDeg) {
  int next = constrain(angle + delta, minDeg, maxDeg);
  if (next != angle) {
    angle = next;
    servo.write(angle);
    telemetryDirty = true;
  }
}

void setGripper(int angle) {
  if (angle != gripperAngle) {
    gripperAngle = angle;
    servoGripper.write(gripperAngle);
    telemetryDirty = true;
  }
}

void homeArm() {
  panAngle     = PAN_HOME_DEG;
  tilt1Angle   = TILT1_HOME_DEG;
  tilt2Angle   = TILT2_HOME_DEG;
  gripperAngle = GRIPPER_OPEN_DEG;
  servoPan.write(panAngle);
  servoTilt1.write(tilt1Angle);
  servoTilt2.write(tilt2Angle);
  servoGripper.write(gripperAngle);
  telemetryDirty = true;
}

const char *driveName(DriveMode mode) {
  switch (mode) {
    case DRIVE_FWD:   return "FWD";
    case DRIVE_BACK:  return "BACK";
    case DRIVE_LEFT:  return "LEFT";
    case DRIVE_RIGHT: return "RIGHT";
    default:          return "STOP";
  }
}

void sendTelemetry() {
  if (!TELEMETRY_ENABLED || !telemetryDirty) return;
  unsigned long now = millis();
  if (now - lastTelemetryMs < TELEMETRY_MIN_MS) return;
  lastTelemetryMs = now;
  telemetryDirty = false;

  Serial.print(F("DRIVE="));
  Serial.print(driveName(driveMode));
  Serial.print(F(" PAN="));
  Serial.print(panAngle);
  Serial.print(F(" TILT1="));
  Serial.print(tilt1Angle);
  Serial.print(F(" TILT2="));
  Serial.print(tilt2Angle);
  Serial.print(F(" GRIP="));
  Serial.println(gripperAngle);
}

bool handleCommand(char cmd) {
  switch (cmd) {
    // Drive
    case 'F': setDrive(DRIVE_FWD);   return true;
    case 'B': setDrive(DRIVE_BACK);  return true;
    case 'L': setDrive(DRIVE_LEFT);  return true;
    case 'R': setDrive(DRIVE_RIGHT); return true;
    case 'S': setDrive(DRIVE_STOP);  return true;

    // Pan (servo is mounted mirrored: P = CCW/left = increasing angle)
    case 'P': stepAxis(servoPan, panAngle,  STEP_DEG, PAN_MIN_DEG, PAN_MAX_DEG); return true;
    case 'p': stepAxis(servoPan, panAngle, -STEP_DEG, PAN_MIN_DEG, PAN_MAX_DEG); return true;

    // Tilt 1 (shoulder, mounted mirrored: T = up = decreasing angle)
    case 'T': stepAxis(servoTilt1, tilt1Angle, -STEP_DEG, TILT1_MIN_DEG, TILT1_MAX_DEG); return true;
    case 't': stepAxis(servoTilt1, tilt1Angle,  STEP_DEG, TILT1_MIN_DEG, TILT1_MAX_DEG); return true;

    // Tilt 2 (forearm)
    case 'U': stepAxis(servoTilt2, tilt2Angle,  STEP_DEG, TILT2_MIN_DEG, TILT2_MAX_DEG); return true;
    case 'u': stepAxis(servoTilt2, tilt2Angle, -STEP_DEG, TILT2_MIN_DEG, TILT2_MAX_DEG); return true;

    // Gripper
    case 'O': setGripper(GRIPPER_OPEN_DEG);  return true;
    case 'C': setGripper(GRIPPER_CLOSE_DEG); return true;

    // Home
    case 'H': homeArm(); return true;

    default: return false;
  }
}

void logRxByte(char cmd, bool handled) {
  if (!RX_DEBUG) return;
  Serial.print(F("RX 0x"));
  uint8_t b = (uint8_t)cmd;
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
  Serial.print(F(" '"));
  Serial.write((b >= 32 && b < 127) ? cmd : '?');
  Serial.print(F("' "));
  Serial.println(handled ? F("OK") : F("unknown, ignored"));
}

void setup() {
  // HC-05 + USB Serial Monitor, shared hardware UART.
  Serial.begin(HC05_BAUD);

  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  setDrive(DRIVE_STOP);

  servoPan.attach(PAN_PIN);
  servoTilt1.attach(TILT1_PIN);
  servoTilt2.attach(TILT2_PIN);
  servoGripper.attach(GRIPPER_PIN);
  homeArm();

  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available() > 0) {
    int b = Serial.read();
    if (b < 0) break;
    char cmd = (char)b;
    if (cmd == '\n' || cmd == '\r' || cmd == ' ') continue;
    bool handled = handleCommand(cmd);
    logRxByte(cmd, handled);
  }
  sendTelemetry();
}
