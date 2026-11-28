"""One place to edit ALL parameters for the ME4550 line-following robot.

CIRCUITPY/CircuitPython firmware required (not MicroPython).
Change RUN_MODE to "diagnostics" for bench tests or "robot" for autonomous.
The GPIO assignments below REPLACE the conflicted SD and line-sensor wires.
"""

RUN_MODE = "robot"  # start here; after tests change to "robot"
MOTORS_ENABLED = True # change True only after wheels-off-ground tests
ENABLE_DISPLAY = False
ENABLE_SD_LOG = True  # run saved to /sd/run_NNN.csv when the run STOPS
REQUIRE_SD_FOR_RUN = False  # True for data-collection trials
ENABLE_SERIAL_LOG = True
# External L298N (REMOVE the ENA and ENB jumpers when using PWM!)
ENA = 0
IN1 = 1
IN2 = 3
ENB = 2
IN3 = 28
IN4 = 5
PWM_FREQUENCY = 100
LEFT_MOTOR_REVERSED = False
RIGHT_MOTOR_REVERSED = False
MAX_MOTOR_PERCENT = 80.
BRAKE_WHEN_STOPPING = True   # L298N both direction inputs HIGH; validate in tests

# Shared with Explorer: X = start (GP14), Y = stop (GP15)
START_BUTTON = 14
STOP_BUTTON = 15

# SparkFun SEN-13582 (SX1509) on Pico Explorer breakout I2C pins
LINE_SDA = 20
LINE_SCL = 21
LINE_ADDRESS = 0x3E
LINE_ACTIVE_HIGH = True   # default: 1 on dark tape; verify in diagnostics
REVERSE_SENSOR_ORDER = False
SENSOR_SPAN_MM = 92  # *center-to-center* outer sensor spacing; verify
SENSOR_CENTER_OFFSET_MM = -5.# enter measured center offset from diagnostic
MAX_ACTIVE_SENSORS = 5

# Ultrasonic sensor; ECHO must be safe at Pico's 3.3V input
ULTRASONIC_TRIG = 26
ULTRASONIC_ECHO = 27
SONAR_PERIOD_S = 0.05
SONAR_TIMEOUT_S = 0.020
STOP_DISTANCE_MM = 150.0
RESUME_DISTANCE_MM = 200.0
CLEAR_DURATION_S = 0.50
# Require observing an actual close-range echo once after power-up before
# permitting robot mode to start. Verify by holding a target 10-25 cm away.
SONAR_PREFLIGHT_REQUIRED = False
SONAR_PREFLIGHT_MIN_MM = 50.0
SONAR_PREFLIGHT_MAX_MM = 300.0
# After a successful preflight, no echo = no target in range. This is not
# proof the sensor is connected; do not run without verifying its operation.
NO_ECHO_MEANS_CLEAR = True

# TUNE THESE PID GAINS (output in percent PWM, position error in mm)
KP = 1.1
KI = 0.00
KD = .25
PID_DERIVATIVE_ON_MEASUREMENT = True
PID_MIN_PERCENT = -45.0
PID_MAX_PERCENT = 45.0

# Speeds and line-loss search
BASE_SPEED_PERCENT = 40
TURN_SPEED_PERCENT = 35
TURN_SLOWDOWN_ERROR_MM = 12.0
SEARCH_FORWARD_PERCENT = 5.0
SEARCH_TURN_PERCENT = 20.0
SEARCH_TIMEOUT_S = 0.25

# Loop, logs, and screen

CONTROL_PERIOD_S = 0.025         # nominal 40 Hz control
LOG_PERIOD_S = 0.050             # nominal 20 Hz measured output
LOG_FLUSH_PERIOD_S = 0.70        # unused: runs are buffered in RAM, saved at stop
DISPLAY_PERIOD_S = 0.50          # 2 Hz screen refresh
PRINT_PERIOD_S = 0.75

# Revised microSD wiring: software SPI because onboard LCD/motors/buttons
# occupy the usual hardware SPI groups. bitbangio.SPI is broken on
# CircuitPython 10.2.1, so softspi.py is used. It is too slow to write while
# driving: each run is held in RAM and written to the card after it stops.
# RAM samples per run (27 bytes each). 1800 at LOG_PERIOD_S=0.05 = 90 s, ~49 kB.
LOG_MAX_SAMPLES = 1800
SD_SCK = 6
SD_MOSI = 7
SD_MISO = 4
SD_CS = 22

# Diagnostic only, test wheels lifted!
DIAG_TEST_SPEED_PERCENT = 65
DIAG_TEST_DURATION_S = 2
