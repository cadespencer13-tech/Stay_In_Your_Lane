"""Thonny/USB interactive diagnostics for ME4550 Stay in Your Lane.

Uses the same hardware drivers and settings as the autonomous program.
No movement unless settings.MOTORS_ENABLED=True AND the user types YES.
"""
import time
import board
import settings as cfg
from sensorbar import SensorBar
from robot_hardware import Motors, Sonar, Button, Screen, CSVLogger, limit




def bits8(value):
    """CircuitPython-safe fixed-width binary printout (no built-in format())."""
    return ''.join('1' if value & (1 << b) else '0'
                   for b in (7, 6, 5, 4, 3, 2, 1, 0))

def capture(bar, n=20, period_s=0.025):
    readings = []
    for _ in range(n):
        readings.append(bar.read())
        time.sleep(period_s)
    return readings


def summary(label, samples):
    counts = [r[2] for r in samples]
    valid = [r[1] for r in samples if r[1] is not None]
    avg_count = sum(counts) / max(1, len(counts))
    avg_pos = sum(valid) / len(valid) if valid else None
    print('%s: mean active=%.2f; mean position=%s mm' % (
        label, avg_count,
        '--' if avg_pos is None else '%.2f' % avg_pos))
    print('  examples:', ', '.join(bits8(r[0]) for r in samples[:8]))
    return avg_count, avg_pos


def do_line_stream(bar):
    print('Hold line under different sensors. Ctrl+C to finish.')
    print('SIGN CONVENTION: positive mm = line to RIGHT; verify physically.')
    try:
        while True:
            bits, mm, count = bar.read()
            print('raw=%s count=%d offset=%s mm' % (
                bits8(bits), count,
                '--' if mm is None else ('%+6.2f' % mm)))
            time.sleep(0.12)
    except KeyboardInterrupt:
        print('Line streaming ended.')


def do_calibrate(bar):
    print('\nCALIBRATION: digital IR array, not analog threshold calibration.')
    print('Adjust sensor height and LED brightness hardware setting as needed.')
    print('Use the SAME 12-mm black tape and floor as the final course.')
    poses = (
        ('white FLOOR (no tape below any eye)', 'white'),
        ('12-mm BLACK TAPE centered under the middle two eyes', 'center'),
        ('tape placed toward the physical LEFT end of the array', 'left'),
        ('tape placed toward the physical RIGHT end of the array', 'right'),
    )
    results = {}
    for instruction, key in poses:
        input('\nPlace sensor over %s; press Enter...' % instruction)
        samples = capture(bar, 30)
        results[key] = summary(key, samples)
    white, center, left, right = (results[k] for k in ('white', 'center', 'left', 'right'))
    print('\nRECOMMENDED SETTINGS / CHECKS:')
    if white[0] >= center[0]:
        print('  White activates as many or more sensors than tape. Try reversing')
        print('  LINE_ACTIVE_HIGH, and/or adjust illumination/mounting height.')
    else:
        print('  Tape activates more eyes than floor: bit polarity looks plausible.')
    if center[1] is not None:
        print('  Set SENSOR_CENTER_OFFSET_MM to approximately %.2f' %
              (cfg.SENSOR_CENTER_OFFSET_MM + center[1]))
    else:
        print('  Center tape not detected; adjust sensor mounting/brightness.')
    if right[1] is not None and left[1] is not None:
        if right[1] > left[1]:
            print('  Positive error appears to point right: keep REVERSE_SENSOR_ORDER.')
        else:
            print('  Error direction reversed: toggle REVERSE_SENSOR_ORDER in settings.py.')
    print('  Confirm SENSOR_SPAN_MM=%g is actual center-to-center eye span.' % cfg.SENSOR_SPAN_MM)
    print('  Manual calibration is not saved automatically; edit settings.py.')


def do_sonar(sonar):
    print('Place a target between 10 and 25 cm; readings in mm.')
    last = time.monotonic() - 1
    for n in range(20):
        now = time.monotonic()
        sonar.update(now)
        if sonar.valid_echo:
            print('%2d: %6.1f mm preflight=%s' %
                  (n+1, sonar.distance_mm, sonar.preflight_passed))
        else:
            print('%2d: NO ECHO (open path OR electrical issue)' % (n+1))
        time.sleep(0.1)
    print('Valid / no echo:', sonar.samples_ok, sonar.samples_no_echo)


def do_motors(motors):
    print('BEFORE TEST: lift BOTH wheels, check battery wiring and L298N EN jumpers.')
    if not cfg.MOTORS_ENABLED:
        print('MOTORS_ENABLED=False in settings.py. No motor test possible.')
        return
    if input('Type exactly YES to run a short motor test: ').strip() != 'YES':
        print('Canceled.'); return
    speed = min(cfg.DIAG_TEST_SPEED_PERCENT, cfg.MAX_MOTOR_PERCENT)
    steps = (
        ('LEFT forward', speed, 0),
        ('RIGHT forward', 0, speed),
        ('BOTH forward', speed, speed),
        ('BOTH backward', -speed, -speed),
        ('RIGHT turn', speed, -speed),
        ('LEFT turn', -speed, speed),
    )
    try:
        for label, l, r in steps:
            print('%s: left=%+g right=%+g' % (label, l, r))
            motors.drive(l, r)
            time.sleep(cfg.DIAG_TEST_DURATION_S)
            motors.stop(brake=False)
            time.sleep(0.4)
    finally:
        motors.stop(brake=False)
        print('Motor test complete, outputs zero.')
    print('If either wheel spins backward, toggle LEFT/RIGHT_MOTOR_REVERSED.')
    print('Check a RIGHT turn command actually turns robot RIGHT before PID run.')


def do_buttons():
    start = Button(cfg.START_BUTTON)
    stop = Button(cfg.STOP_BUTTON)
    print('Press X then Y; test for 8 seconds. Values 1=pressed.')
    end = time.monotonic() + 8
    while time.monotonic() < end:
        print('X=%s Y=%s' % (int(start.pressed()), int(stop.pressed())))
        time.sleep(0.25)


def do_sd():
    log = CSVLogger()
    try:
        if not log.mounted:
            print('SD mount failed:', log.error)
            return
        if log.start():
            try:
                for n in range(12):
                    log.sample(n * 0.05, 0.05, 'DIAGNOSTIC', 0x18, 2,
                               0.0, 250.0, 0.0, 0.0)
                log.flush()
            finally:
                saved = log.close()
            if saved:
                print('SD test: CSV created; open /sd/run_XXX.csv and verify 12 rows.')
            else:
                print('SD test FAILED while writing:', log.error)
        else:
            print('SD file creation failed:', log.error)
    finally:
        # Releasing the bus allows typing 'sd' again without a reboot.
        if log.mounted:
            if log.unmount():
                print('SD: unmounted and SPI pins released; safe to retry.')


def run():
    print('ME4550 - Stay in Your Lane | DIAGNOSTICS MODE')
    print('Always test wheels off ground before autonomous use.')
    motors = Motors()
    try:
        # Initialize each peripheral only when requested so a broken sensor
        # does not prevent independent motor, SD, button or display testing.
        screen = None
        sonar = None
        line = None
        print('\nMenu: line | calibrate | sonar | motors | buttons | sd | display | help | quit')
        while True:
            try:
                command = input('\nDiagnostic command> ').strip().lower()
            except (EOFError, KeyboardInterrupt):
                break
            try:
                if command in ('help', '?'):
                    print('line=live bits+mm; calibrate=4-step sensor setup;')
                    print('sonar=20 ranging tests; motors=wheel spin test;')
                    print('buttons=Explorer X/Y test; sd=CSV write test;')
                    print('display=LCD display; quit=exit diagnostics')
                elif command in ('line', 'calibrate'):
                    if line is None:
                        line = SensorBar()
                        line.begin()
                        print('SparkFun detected at 0x%02X' % cfg.LINE_ADDRESS)
                    if command == 'line':
                        do_line_stream(line)
                    else:
                        do_calibrate(line)
                elif command == 'sonar':
                    if sonar is None:
                        sonar = Sonar()
                    do_sonar(sonar)
                elif command == 'motors':
                    do_motors(motors)
                elif command == 'buttons':
                    do_buttons()
                elif command == 'sd':
                    do_sd()
                elif command == 'display':
                    if screen is None:
                        screen = Screen()
                    screen.update('TEST DISPLAY', 0.0, 250.0, 0x18, 20, 20)
                    print('Display test sent. Check screen for TEST DISPLAY.')
                elif command in ('quit', 'q', 'exit'):
                    break
                else:
                    print('Unknown command. Enter help.')
            except KeyboardInterrupt:
                motors.stop(brake=False)
                print('Test interrupted; motors stopped.')
            except Exception as exc:
                motors.stop(brake=False)
                print('Test failed:', repr(exc))
    finally:
        motors.stop(brake=False)
        print('Diagnostics ended; motors stopped.')
