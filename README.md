# Object Avoidance Robot

This repository holds the Arduino sketch, wiring diagrams, and reference image for an obstacle-avoiding robot car built with an Arduino Uno, an L298N motor driver, an HC-SR04 ultrasonic sensor, and a servo mount.

![3D model](object_avdrobot.png)

## Contents

- `obs_avd.ino` - Arduino sketch using `Servo` and `NewPing` to measure distance, scan left and right when blocked, and drive the motors with PWM speed control.
- `object_avdrobot.png` - 3D model image of the robot.
- `object_avoidance_bb.png` - Breadboard wiring diagram.
- `schematic_object_avoidance_robot.png` - Circuit schematic.
- `LICENSE` - Repository license.

## Hardware Used

- 1 x Arduino Uno
- 1 x L298N motor driver board
- 2 x DC geared motors with wheels
- 1 x HC-SR04 ultrasonic sensor
- 1 x servo motor to rotate the sensor
- 2 x 3.7 V Li-ion batteries in series (about 7.4 V)
- Chassis, switch, and jumper wires

## Pin Mapping (`obs_avd.ino`)

- Left motor (`ENA`, `IN1`, `IN2`): pins `11` (PWM), `4`, `5`
- Right motor (`ENB`, `IN3`, `IN4`): pins `3` (PWM), `6`, `7`
- Ultrasonic sensor (`trig_pin`, `echo_pin`): pins `A2`, `A1`
- Servo signal: pin `10`

Default settings in the sketch:

- `maximum_distance`: `200 cm`
- `OBSTACLE_DISTANCE`: `45 cm`
- `motorSpeed`: `180` (PWM range `0` to `255`)

## Circuit Diagram

![Circuit Diagram](object_avoidance_bb.png)

## How It Works

1. On startup, the servo centers at 90 degrees and waits one second.
2. The loop reads the front distance using `NewPing` every 50 ms.
3. If the distance is greater than `45 cm`, the robot drives forward.
4. When an obstacle is within `45 cm`, the robot stops, reverses briefly, scans left and right with the servo, and turns toward the clearer side.

## How to Run

1. Install the Arduino IDE and add the `NewPing` library (`Servo` is built in).
2. Wire the parts using `object_avoidance_bb.png` and `schematic_object_avoidance_robot.png`.
3. Open `obs_avd.ino`, select Arduino Uno and the correct serial port, and upload.
4. Place the robot on a flat surface and switch on the battery pack.

## Possible Next Steps

- Add IR sensors for cliff or edge detection.
- Tune turn angles or add closed-loop speed control.
- Add wireless manual override via Bluetooth or Wi-Fi.
