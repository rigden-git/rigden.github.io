# Autonomous Camera RC Car

This folder contains the Wokwi circuit and Arduino sketch for the third project in Rigden's Maker Log.

## Files

- `diagram.json`: complete Wokwi circuit layout.
- `sketch.ino`: Arduino obstacle-avoidance controller.
- `libraries.txt`: Wokwi library dependency.

## Open the simulation

1. Open [Wokwi Arduino Uno](https://wokwi.com/projects/new/arduino-uno).
2. Replace the contents of `diagram.json` with the contents of this folder's `diagram.json`.
3. Replace `sketch.ino` with this folder's `sketch.ino`.
4. Add the library named in `libraries.txt` through Wokwi's Library Manager if it is not added automatically.
5. Start the simulation.
6. Click each HC-SR04 sensor and move its distance slider to test obstacles.
7. Press the red E-STOP button (or press X when the circuit has focus) to test the stop input.

## What is simulated

- Three HC-SR04 sensors check front, left, and right clearance.
- The Arduino compares the readings and chooses forward, a gentle steering correction, a left/right pivot, or a safe stop.
- The servo represents a camera pan bracket.
- The MPU6050 provides tilt information.
- The I2C LCD displays sensor readings and operating status.
- The buzzer signals an obstacle.
- Six LEDs, each with a series resistor, display the motor-driver control signals.

## Important Wokwi limitation

Wokwi's published supported-hardware list includes the Arduino Uno, HC-SR04, servo, LCD1602, MPU6050, LEDs, resistors and buzzer, but does not list an L298N driver or ordinary brushed DC gear motors. Therefore, the six LEDs are a visual representation of the six L298N control inputs. The simulation tests the controller logic, not physical wheel movement.

## Physical prototype

For a physical low-voltage model, the six motor-driver signals are:

| Arduino Uno | Dual H-bridge driver |
|---|---|
| D5 | ENA (left motor speed/PWM) |
| D6 | IN1 |
| D7 | IN2 |
| D8 | IN3 |
| D9 | IN4 |
| D10 | ENB (right motor speed/PWM) |

Connect the left and right geared DC motors to the driver's two motor output channels. Follow the exact driver module documentation for its logic supply, motor supply, enable jumpers and current limits. The motor battery must be suitable for the motors and driver. Do not power the motors from the Uno 5V pin. All controller and driver grounds must share a common reference. Have a teacher or workshop supervisor check the physical wiring before any powered test.

The servo may require a separate regulated 5V supply in the physical build. Join its ground to the controller ground. Keep the camera electronics and controller protected from motor electrical noise.

## Camera

A camera module is not simulated by this Wokwi circuit. The physical design leaves room for a separate camera module and live video link. The first version uses the ultrasonic sensors for automatic obstacle decisions; the camera is for visual monitoring, not AI object recognition.

## Limitations to document

- Ultrasonic sensors can give poor readings on angled, soft, narrow or irregular surfaces.
- The sensors are read sequentially with a pause to reduce cross-talk.
- This version does not have a rear-facing sensor, so it does not automatically reverse.
- Pivot time must be calibrated for the actual wheelbase and motor speed.
- The MPU6050 tilt threshold and the obstacle distances need real-world testing.
