Stay in Your Lane – Line-Following Robot

An autonomous 2WD robot that follows a black tape line with PID steering and stops for obstacles. Built for ME 4550 – Mechatronics at Ohio University.

Hardware
- Raspberry Pi Pico W + Pimoroni Pico Explorer (CircuitPython)
- SparkFun 8-element line sensor array (I2C)
- HC-SR04 ultrasonic sensor
- L298N motor driver + 2 DC gear motors

How It Works
- Press X to start and Y to stop.
- The PID controller keeps the robot centered on the line.
- The robot stops if an obstacle is within 150 mm and resumes once the path is clear.
- If the line is lost, the robot turns to search for it, then stops if the line isn't found.
- Each run is logged to microSD as a CSV file.

Files
- code.py – startup entry point
- settings.py – all pins, PID gains and speeds
- robot_main.py – main control loop
- PID.py, sensorbar.py, robot_hardware.py – controller and hardware drivers
- diagnostics.py – bench tests

Setup
- Copy all files to the Pico's CIRCUITPY drive.
- Set RUN_MODE = "diagnostics" in settings.py and test the sensors and motors with the wheels lifted.
- Set RUN_MODE = "robot", place the robot on the line and press X.
