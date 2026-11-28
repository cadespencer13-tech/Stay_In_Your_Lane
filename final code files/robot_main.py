"""ME4550 - Stay in Your Lane. Autonomous line following + obstacle stop.

Runs under CIRCUITPY CircuitPython (code.py dispatcher); supplied ZIP modules
are CircuitPython, NOT MicroPython. Configure PID and GPIO in settings.py.
Use diagnostics mode FIRST. Motors disabled by default for safe testing.
"""
import time
import settings as cfg
from pid import PID
from sensorbar import SensorBar
from robot_hardware import Motors, Sonar, Button, Screen, CSVLogger, limit

IDLE = 'IDLE'
FOLLOW = 'FOLLOW'
SEARCH = 'SEARCH'
OBSTACLE = 'OBSTACLE_STOP'
LOST = 'LINE_LOST'
FAULT = 'FAULT'




def bits8(value):
    """CircuitPython-safe fixed-width binary printout (no built-in format())."""
    return ''.join('1' if value & (1 << b) else '0'
                   for b in (7, 6, 5, 4, 3, 2, 1, 0))

class Robot:
    def __init__(self):
        self.motors = Motors()      # Outputs safe before sensors initialize
        self.x = Button(cfg.START_BUTTON)
        self.y = Button(cfg.STOP_BUTTON)
        self.screen = Screen()
        self.bar = SensorBar()
        self.bar.begin()
        self.sonar = Sonar()
        self.logger = CSVLogger()
        self.pid = PID(cfg.KP, cfg.KI, cfg.KD, setpoint=0.0,
                       output_limits=(cfg.PID_MIN_PERCENT, cfg.PID_MAX_PERCENT),
                       derivative_on_measurement=cfg.PID_DERIVATIVE_ON_MEASUREMENT)
        self.state = IDLE
        self.bits = 0
        self.active = 0
        self.error = None
        self.last_seen_error = 0.0
        self.lost_since = None
        self.clear_since = None
        self.t0 = time.monotonic()
        self.last_step = self.t0
        self.dt_s = 0.0
        self.last_log = self.t0
        self.last_flush = self.t0
        self.last_print = self.t0
        self.last_display = self.t0
        self.last_i2c_error = None
        self.sensor_fault = False
        self.pending_start = False
        print('\nSTAY IN YOUR LANE - READY')
        print('Press X (Explorer) to start; press Y to stop.')
        print('For sonar preflight, place a target 10-25 cm away until PRECHECK=YES.')
        print('Motors enabled:', cfg.MOTORS_ENABLED, 'SD mounted:', self.logger.mounted)

    def stop(self, cause=IDLE):
        self.motors.stop()
        self.pid.reset()
        self.lost_since = None
        self.clear_since = None
        self.state = cause
        self.logger.close()
        print('STOP:', cause)

    def start(self, now):
        if cfg.SONAR_PREFLIGHT_REQUIRED and not self.sonar.preflight_passed:
            print('X ignored: ultrasonic preflight not verified. Place target 10-25 cm ahead.')
            return
        if self.error is None:
            print('X ignored: line not detected. Place sensor over black tape.')
            return
        if cfg.REQUIRE_SD_FOR_RUN and not self.logger.mounted:
            print('X ignored: SD required but not mounted.')
            return
        if cfg.ENABLE_SD_LOG:
            log_open = self.logger.start()
            if not log_open:
                print('WARNING: run will not be logged:', self.logger.error)
                if cfg.REQUIRE_SD_FOR_RUN:
                    return
        self.pid.reset()
        self.lost_since = None
        self.clear_since = None
        self.last_seen_error = self.error
        self.t0 = now
        self.last_step = now
        self.last_log = now - cfg.LOG_PERIOD_S
        self.state = FOLLOW
        print('START RUN | KP=%g KI=%g KD=%g' % (cfg.KP, cfg.KI, cfg.KD))
        if not cfg.MOTORS_ENABLED:
            print('BENCH MODE: motor outputs disabled in settings.py')

    def update_sensors(self, now):
        if self.sensor_fault:
            return False
        try:
            self.bits, self.error, self.active = self.bar.read()
        except (OSError, RuntimeError) as exc:
            self.last_i2c_error = repr(exc)
            self.sensor_fault = True
            self.stop(FAULT)
            print('I2C read failed:', self.last_i2c_error)
            return False
        self.sonar.update(now)
        return True

    def path_is_clear(self):
        dist = self.sonar.distance_mm
        if dist is not None:
            return dist >= cfg.RESUME_DISTANCE_MM
        return bool(cfg.NO_ECHO_MEANS_CLEAR and self.sonar.preflight_passed)

    def process(self, now):
        # Obstacle overrides PID and line recovery. Stop promptly on threshold.
        dist = self.sonar.distance_mm
        if self.state in (FOLLOW, SEARCH) and dist is not None and dist <= cfg.STOP_DISTANCE_MM:
            self.motors.stop(brake=True)
            self.pid.reset()
            self.state = OBSTACLE
            self.clear_since = None
            return
        if self.state == OBSTACLE:
            self.motors.stop(brake=True)
            if self.path_is_clear():
                if self.clear_since is None:
                    self.clear_since = now
                elif now - self.clear_since >= cfg.CLEAR_DURATION_S:
                    self.pid.reset()
                    self.lost_since = None
                    self.state = FOLLOW
            else:
                self.clear_since = None
            return

        if self.error is None:
            self.pid.reset()
            if self.lost_since is None:
                self.lost_since = now
            if now - self.lost_since > cfg.SEARCH_TIMEOUT_S:
                self.stop(LOST)
                return
            self.state = SEARCH
            direction = 1 if self.last_seen_error >= 0 else -1
            # Positive position means tape on right: left motor faster.
            left = cfg.SEARCH_FORWARD_PERCENT + direction * cfg.SEARCH_TURN_PERCENT
            right = cfg.SEARCH_FORWARD_PERCENT - direction * cfg.SEARCH_TURN_PERCENT
            self.motors.drive(left, right)
            return

        self.lost_since = None
        self.state = FOLLOW
        self.last_seen_error = self.error
        steering_pid = self.pid(self.error, now)
        # pid has setpoint=0, so for tape on right (e>0) output is negative.
        # left = base - negative => left faster, steering RIGHT.
        speed = cfg.TURN_SPEED_PERCENT if abs(self.error) > cfg.TURN_SLOWDOWN_ERROR_MM \
                else cfg.BASE_SPEED_PERCENT
        self.motors.drive(speed - steering_pid, speed + steering_pid)

    def write_log(self, now):
        if self.state not in (FOLLOW, SEARCH, OBSTACLE) or self.logger.file is None:
            return
        if now - self.last_log < cfg.LOG_PERIOD_S:
            return
        self.last_log = now
        try:
            self.logger.sample(now - self.t0, self.dt_s, self.state,
                               self.bits, self.active, self.error,
                               self.sonar.distance_mm,
                               self.motors.left, self.motors.right)
        except Exception as exc:
            print('microSD logging failed:', repr(exc))
            self.logger.close()
            if cfg.REQUIRE_SD_FOR_RUN:
                self.stop(FAULT)

    def run(self):
        print('Tip: press Y to stop; press X to start again.')
        try:
            while True:
                now = time.monotonic()
                # Y = STOP. Motors are cut immediately and the robot stays
                # stopped until X is pressed again. The rest of the loop keeps
                # running (sensors, status prints). A physical power cutoff is
                # still necessary; software cannot guarantee instant response.
                if self.y.pressed():
                    self.motors.stop()
                    self.pending_start = False      # ignore X while Y is held
                    if self.state not in (IDLE, LOST, FAULT):
                        self.stop(IDLE)
                elif self.x.pressed_edge(now):
                    self.pending_start = True
                if now - self.last_step >= cfg.CONTROL_PERIOD_S:
                    self.dt_s = now - self.last_step
                    self.last_step = now
                    if self.update_sensors(now):
                        if self.pending_start:
                            self.pending_start = False
                            if self.state in (IDLE, LOST) and not self.sensor_fault:
                                self.start(now)
                        if self.state in (FOLLOW, SEARCH, OBSTACLE):
                            self.process(now)
                        self.write_log(now)
                if now - self.last_flush >= cfg.LOG_FLUSH_PERIOD_S:
                    self.last_flush = now
                    try:
                        self.logger.flush()
                    except Exception as exc:
                        print('SD flush error:', repr(exc))
                        self.logger.close()
                        if cfg.REQUIRE_SD_FOR_RUN:
                            self.stop(FAULT)
                if now - self.last_display >= cfg.DISPLAY_PERIOD_S:
                    self.last_display = now
                    state = self.state
                    if self.state == IDLE and cfg.SONAR_PREFLIGHT_REQUIRED:
                        state = 'READY' if self.sonar.preflight_passed else 'SONAR CHECK'
                    self.screen.update(state, self.error, self.sonar.distance_mm,
                                       self.bits, self.motors.left, self.motors.right)
                if now - self.last_print >= cfg.PRINT_PERIOD_S:
                    self.last_print = now
                    print('%s bits=%s err=%s mm distance=%s mm L/R=%.0f/%.0f PRECHECK=%s' % (
                        self.state, bits8(self.bits),
                        '--' if self.error is None else ('%.1f' % self.error),
                        '--' if self.sonar.distance_mm is None else ('%.0f' % self.sonar.distance_mm),
                        self.motors.left, self.motors.right,
                        'YES' if self.sonar.preflight_passed else 'NO'))
                time.sleep(0.002)
        except KeyboardInterrupt:
            print('Stopped from Thonny')
        finally:
            self.motors.stop()
            self.logger.close()


def run():
    robot = Robot()
    robot.run()
