# HC-05 Serial Output Parsing Guide (RoverLink)

This guide explains how to wire and parse the serial bytes output by an **HC-05 Bluetooth module** on your microcontroller (Arduino, ESP32, or STM32) when controlled by the **RoverLink** Android app.

---

## 1. Hardware Wiring & Baud Rate

* **Default HC-05 Data-Mode Baud Rate:** `9600 bps` (8N1 — 8 data bits, no parity, 1 stop bit).
* **Cross-Wired Serial Connections:**
  * `HC-05 TXD` → `Microcontroller RX` (data flowing *out* of the HC-05 from the phone)
  * `HC-05 RXD` → `Microcontroller TX` *(use a 1kΩ / 2kΩ voltage divider if your MCU uses 5V logic, since HC-05 RXD is 3.3V)*
  * `HC-05 VCC` → `5V` (for standard JY-MCU / breakout boards labeled `3.6V–6V`)
  * `HC-05 GND` → `GND` (common ground with microcontroller and motor/servo power)

> **Tip for Arduino Uno/Nano:** Use `SoftwareSerial` (e.g., pins 10 and 11) for the HC-05 so hardware `Serial` (pins 0 and 1) remains free for USB uploading and Serial Monitor debugging.

---

## 2. Single-Character Command Table

By default, RoverLink transmits **1 raw ASCII byte** per command with **no newline** (`appendNewline = false`).

### Transporter Movement
| Character | Action | Transmission Behavior |
| :---: | :--- | :--- |
| `F` | Drive Forward | Sent when Forward pad is pressed |
| `B` | Drive Backward | Sent when Backward pad is pressed |
| `L` | Turn Left | Sent when Left pad is pressed |
| `R` | Turn Right | Sent when Right pad is pressed |
| `S` | Stop Motors | Sent automatically on pad release and STOP button |

### 4-Servo Arm (1 Pan, 2 Tilt, 1 Gripper)
| Character | Axis | Action | Transmission Behavior |
| :---: | :--- | :--- | :--- |
| `P` | Pan (Base) | Rotate CCW / Left | Repeats every `110 ms` while held |
| `p` | Pan (Base) | Rotate CW / Right | Repeats every `110 ms` while held |
| `T` | Tilt 1 (Shoulder) | Move Up | Repeats every `110 ms` while held |
| `t` | Tilt 1 (Shoulder) | Move Down | Repeats every `110 ms` while held |
| `U` | Tilt 2 (Forearm) | Move Up | Repeats every `110 ms` while held |
| `u` | Tilt 2 (Forearm) | Move Down | Repeats every `110 ms` while held |
| `O` | Gripper (Claw) | Open Claw | Sent on Open press |
| `C` | Gripper (Claw) | Close Claw | Sent on Close press |
| `H` | All Arm Servos | Home Position | Resets arm servos to neutral pose |

*(All characters and the repeat rate can be changed inside the app's **Command Map** sheet.)*

---

## 3. How to Parse the HC-05 Output (Arduino Example)

Because RoverLink sends single ASCII characters, use `hc05.available() > 0` and read one byte at a time with `hc05.read()`. Ignore whitespace (`\r`, `\n`, `' '`) in case **Append Newline** is enabled in settings.

```cpp
#include <Servo.h>
#include <SoftwareSerial.h>

// HC-05 TX -> Pin 10 (Arduino RX), HC-05 RX -> Pin 11 (Arduino TX)
SoftwareSerial hc05(10, 11);

// 4 Arm Servos
Servo servoPan;
Servo servoTilt1;
Servo servoTilt2;
Servo servoGripper;

// Current Servo Angles (0 - 180)
int panAngle = 90;
int tilt1Angle = 90;
int tilt2Angle = 90;
const int STEP_DEG = 4;
const int GRIPPER_OPEN_DEG = 120;
const int GRIPPER_CLOSE_DEG = 35;

void setup() {
  Serial.begin(9600);
  hc05.begin(9600); // HC-05 default baud rate

  servoPan.attach(3);
  servoTilt1.attach(5);
  servoTilt2.attach(6);
  servoGripper.attach(9);

  homeArm();
  stopTransporter();
}

void loop() {
  while (hc05.available() > 0) {
    char cmd = (char)hc05.read();

    // Ignore optional line endings or spaces
    if (cmd == '\n' || cmd == '\r' || cmd == ' ') {
      continue;
    }

    handleCommand(cmd);
  }
}

void handleCommand(char cmd) {
  switch (cmd) {
    // --- Transporter Drive ---
    case 'F': moveForward();  break;
    case 'B': moveBackward(); break;
    case 'L': turnLeft();     break;
    case 'R': turnRight();    break;
    case 'S': stopTransporter(); break;

    // --- Pan Servo ---
    case 'P':
      panAngle = constrain(panAngle - STEP_DEG, 0, 180);
      servoPan.write(panAngle);
      break;
    case 'p':
      panAngle = constrain(panAngle + STEP_DEG, 0, 180);
      servoPan.write(panAngle);
      break;

    // --- Tilt 1 Servo ---
    case 'T':
      tilt1Angle = constrain(tilt1Angle + STEP_DEG, 0, 180);
      servoTilt1.write(tilt1Angle);
      break;
    case 't':
      tilt1Angle = constrain(tilt1Angle - STEP_DEG, 0, 180);
      servoTilt1.write(tilt1Angle);
      break;

    // --- Tilt 2 Servo ---
    case 'U':
      tilt2Angle = constrain(tilt2Angle + STEP_DEG, 0, 180);
      servoTilt2.write(tilt2Angle);
      break;
    case 'u':
      tilt2Angle = constrain(tilt2Angle - STEP_DEG, 0, 180);
      servoTilt2.write(tilt2Angle);
      break;

    // --- Gripper Servo ---
    case 'O':
      servoGripper.write(GRIPPER_OPEN_DEG);
      break;
    case 'C':
      servoGripper.write(GRIPPER_CLOSE_DEG);
      break;

    // --- Home Arm ---
    case 'H':
      homeArm();
      break;

    default:
      break;
  }
}

void homeArm() {
  panAngle = 90;
  tilt1Angle = 90;
  tilt2Angle = 90;
  servoPan.write(panAngle);
  servoTilt1.write(tilt1Angle);
  servoTilt2.write(tilt2Angle);
  servoGripper.write(GRIPPER_OPEN_DEG);
}

// Replace with your motor driver (L298N / TB6612FNG) pin logic
void moveForward()     { /* IN1=HIGH, IN2=LOW,  IN3=HIGH, IN4=LOW  */ }
void moveBackward()    { /* IN1=LOW,  IN2=HIGH, IN3=LOW,  IN4=HIGH */ }
void turnLeft()        { /* IN1=LOW,  IN2=HIGH, IN3=HIGH, IN4=LOW  */ }
void turnRight()       { /* IN1=HIGH, IN2=LOW,  IN3=LOW,  IN4=HIGH */ }
void stopTransporter() { /* IN1=LOW,  IN2=LOW,  IN3=LOW,  IN4=LOW  */ }
```

---

## 4. Sending Telemetry Back to the App (`RX`)

RoverLink's **Serial Monitor** listens for newline-terminated ASCII strings (`\n`) from your microcontroller. Send status lines back via `hc05.println(...)`:

```cpp
hc05.println("READY");
```

Each newline-terminated line appears in the app's **Serial Monitor** tagged as `[RX]`.

---

## 5. Common Parsing Pitfalls

1. **Wrong Baud Rate:** Most HC-05 modules ship at `9600` in data mode (`38400` is only for AT-command mode unless reconfigured). Garbage characters usually mean a baud mismatch.
2. **Case Sensitivity:** `P` (Pan CCW) and `p` (Pan CW) are distinct ASCII characters—do not call `toUpperCase()` on incoming bytes.
3. **Power Brownouts:** Never power 4 servos from the Arduino `5V` pin; a servo stall can reset the HC-05 and drop the Bluetooth link. Use a dedicated `5V–6V` external battery/BEC with shared `GND`.
