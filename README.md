# This project

A two-wheeled self-balancing robot using an ESP32 microcontroller. The robot uses an LQR (Linear-Quadratic Regulator) controller to maintain balance and handle movement.

The robot is controlled wirelessly via a web interface that communicates with the ESP32 using WebSockets.

<div align="center">
  <img width="304" height="304" alt="demo_gif" src="https://github.com/user-attachments/assets/e8e98e82-e3b1-4330-b38d-4318e40e1213" />

  [Demo video](https://drive.google.com/file/d/1UlCbfOZyndNYS5EZJVVjxTIb3gPuDq2X/view?usp=sharing)
</div>

## Features

- **Self-balancing:** Uses an LQR controller to automatically maintain balance.
- **Wireless Control:** A web interface on a phone or computer to control the robot's movement (forward, backward, turn left, turn right).
- **Multi-core Processing:** Leverages the dual cores of the ESP32:
  - **Core 0:** Handles network tasks (WiFi, Web Server, WebSockets).
  - **Core 1:** Runs the main control loop, executing the LQR algorithm and reading sensor data.
- **Status LED:**
  - **Fast Blinking:** MPU6050 connection error.
  - **Slow Blinking:** Waiting for WiFi connection.
  - **Solid On:** Connected to WiFi and ready to operate.

## Hardware used

- ESP32-DevKit 30 pins microcontroller.
- GY-521 MPU6050 sensor.
- 3x 18650 bateries in series.
- L298N dual H-bridge motor driver.
- 2 DC motors GA25 370 280RPM with encoders.
- 2-wheel robot chassis that I bought online.

## Required Libraries

These libraries can be installed though the Arduino IDE Library Manager:

- [Kalman Filter Library](https://github.com/TKJElectronics/KalmanFilter) by Kristian Lauszus (TKJ Electronics)
- [MPU6050](https://github.com/ElectronicCats/mpu6050) by Electronic Cats
- [WebSockets](https://github.com/Links2004/arduinoWebSockets) by Markus Sattler

The `Wire`, `WiFi`, and `WebServer` libraries are included with the ESP32 core for Arduino.

## Wiring Diagram

![wiring_diagram.png](img/wiring_diagram.png)

## Pinout Diagram

| Component        | ESP32 Pin       |
|:-----------------|:----------------|
| **H-Bridge**     |                 |
| `ENA`            | `32`            |
| `IN1`            | `33`            |
| `IN2`            | `25`            |
| `IN3`            | `26`            |
| `IN4`            | `27`            |
| `ENB`            | `14`            |
| **Encoder**      |                 |
| `S1L` (Left)     | `19`            |
| `S2L` (Left)     | `18`            |
| `S1R` (Right)    | `17`            |
| `S2R` (Right)    | `16`            |
| **MPU6050**      |                 |
| `SDA`            | `21` (I2C SDA)  |
| `SCL`            | `22` (I2C SCL)  |
| **Status LED**   | `LED_BUILTIN`   |

## Code Structure

- **`main.ino`**: The main file containing the program logic.
  - `setup()`: Initializes pins, sensors, controllers, WiFi, and creates the task for Core 0.
  - `loop()`: The main loop running on Core 1, which reads sensors, calculates the LQR control signal, and drives the motors at a high frequency.
  - `Core0code()`: The function running on Core 0, dedicated to handling network connections (WebServer and WebSocket).
  - Calculation functions: `getAngle()`, `gettheta()`, `getphi()`, `getlqr()`.
  - Interrupt Service Routines: `updateLeft()`, `updateRight()` for counting encoder pulses.

- **`webhandler.h`**: Contains the user interface and client-side logic.
  - `htmlPage`: A large string literal containing all the HTML, CSS, and JavaScript for the control web page.
  - `webHandle()`: Sends the web page to the client upon request.
  - `webSocketEvent()`: Handles messages received from the client via WebSocket (e.g., control commands like 'up', 'down', 'stop').
