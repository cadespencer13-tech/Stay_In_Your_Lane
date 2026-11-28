"""Shared hardware helpers for the line-following program and diagnostics."""
import time
import board
import digitalio
import pwmio
import settings as cfg




def bits8(value):
    """CircuitPython-safe fixed-width binary printout (no built-in format())."""
    return ''.join('1' if value & (1 << b) else '0'
                   for b in (7, 6, 5, 4, 3, 2, 1, 0))

def pin(number):
    return getattr(board, 'GP' + str(number))


def limit(value, minimum, maximum):
    return max(minimum, min(maximum, value))


class Button:
    def __init__(self, gpio):
        self.input = digitalio.DigitalInOut(pin(gpio))
        self.input.direction = digitalio.Direction.INPUT
        self.input.pull = digitalio.Pull.UP
        self.previous = False
        self.last_pressed = -1.0

    def pressed(self):
        return not self.input.value

    def pressed_edge(self, now):
        active = self.pressed()
        edge = active and not self.previous and now - self.last_pressed > 0.25
        if edge:
            self.last_pressed = now
        self.previous = active
        return edge


class Motors:
    def __init__(self):
        self.ena = pwmio.PWMOut(pin(cfg.ENA), frequency=cfg.PWM_FREQUENCY, duty_cycle=0)
        self.enb = pwmio.PWMOut(pin(cfg.ENB), frequency=cfg.PWM_FREQUENCY, duty_cycle=0)
        self.in1 = self._out(cfg.IN1)
        self.in2 = self._out(cfg.IN2)
        self.in3 = self._out(cfg.IN3)
        self.in4 = self._out(cfg.IN4)
        self.left = 0.0
        self.right = 0.0
        self.stop(brake=False)

    def _out(self, number):
        out = digitalio.DigitalInOut(pin(number))
        out.direction = digitalio.Direction.OUTPUT
        out.value = False
        return out

    @staticmethod
    def _apply(pwm, p1, p2, value, invert):
        if not cfg.MOTORS_ENABLED:
            pwm.duty_cycle = 0
            p1.value = False
            p2.value = False
            return
        value = -value if invert else value
        pwm.duty_cycle = 0  # change directions with PWM disabled
        p1.value = value > 0
        p2.value = value < 0
        pwm.duty_cycle = int(abs(value) * 65535.0 / 100.0)

    def drive(self, left, right):
        left = limit(left, -cfg.MAX_MOTOR_PERCENT, cfg.MAX_MOTOR_PERCENT)
        right = limit(right, -cfg.MAX_MOTOR_PERCENT, cfg.MAX_MOTOR_PERCENT)
        self.left = left if cfg.MOTORS_ENABLED else 0.0
        self.right = right if cfg.MOTORS_ENABLED else 0.0
        self._apply(self.ena, self.in1, self.in2, self.left,
                    cfg.LEFT_MOTOR_REVERSED)
        self._apply(self.enb, self.in3, self.in4, self.right,
                    cfg.RIGHT_MOTOR_REVERSED)

    def stop(self, brake=None):
        if brake is None:
            brake = cfg.BRAKE_WHEN_STOPPING
        self.left = 0.0
        self.right = 0.0
        self.ena.duty_cycle = 0
        self.enb.duty_cycle = 0
        self.in1.value = False
        self.in2.value = False
        self.in3.value = False
        self.in4.value = False
        if brake and cfg.MOTORS_ENABLED:
            # L298N short brake: IN1=IN2=HIGH, EN=HIGH; test at low speed.
            self.in1.value = self.in2.value = True
            self.in3.value = self.in4.value = True
            self.ena.duty_cycle = 65535
            self.enb.duty_cycle = 65535


class Sonar:
    def __init__(self):
        import adafruit_hcsr04  # supplied in ZIP
        self.sensor = adafruit_hcsr04.HCSR04(
            trigger_pin=pin(cfg.ULTRASONIC_TRIG),
            echo_pin=pin(cfg.ULTRASONIC_ECHO),
            timeout=cfg.SONAR_TIMEOUT_S)
        self.distance_mm = None
        self.valid_echo = False
        self.last_sample = time.monotonic() - cfg.SONAR_PERIOD_S
        self.preflight_passed = False
        self.samples_ok = 0
        self.samples_no_echo = 0

    def update(self, now):
        if now - self.last_sample < cfg.SONAR_PERIOD_S:
            return False
        self.last_sample = now
        try:
            measured = float(self.sensor.distance) * 10.0
            if measured <= 0 or measured > 4000:
                raise RuntimeError('Ultrasonic reading out of range')
            self.distance_mm = measured
            self.valid_echo = True
            self.samples_ok += 1
            if cfg.SONAR_PREFLIGHT_MIN_MM <= measured <= cfg.SONAR_PREFLIGHT_MAX_MM:
                self.preflight_passed = True
        except (RuntimeError, ValueError, OverflowError):
            self.distance_mm = None
            self.valid_echo = False
            self.samples_no_echo += 1
        return True


class Screen:
    """Optional LCD display. Falls back to USB serial if display init fails."""
    def __init__(self):
        self.labels = None
        if not cfg.ENABLE_DISPLAY:
            return
        try:
            import displayio
            import busio
            import terminalio
            from adafruit_display_text import label
            from adafruit_st7789 import ST7789
            try:
                from fourwire import FourWire
            except ImportError:
                from displayio import FourWire
            displayio.release_displays()
            spi = busio.SPI(board.GP18, board.GP19)
            dbus = FourWire(spi, command=board.GP16, chip_select=board.GP17)
            self.display = ST7789(dbus, width=240, height=240,
                                  rowstart=80, rotation=180)
            group = displayio.Group()
            lines = []
            for row in range(7):
                text = label.Label(terminalio.FONT, text=' ', color=0xFFFFFF,
                                   scale=1, x=6, y=14 + 31 * row)
                group.append(text)
                lines.append(text)
            self.display.root_group = group
            self.labels = lines
            self.update('BOOT', None, None, 0, 0, 0)
        except Exception as exc:
            self.labels = None
            print('Display unavailable (check firmware/MPY version):', repr(exc))

    def update(self, state, error_mm, range_mm, bits, left, right):
        if self.labels is None:
            return
        messages = [
            'STAY IN YOUR LANE',
            'STATE: ' + state,
            'ERROR: ' + ('--' if error_mm is None else '%.1f mm' % error_mm),
            'DIST:  ' + ('--' if range_mm is None else '%.0f mm' % range_mm),
            'SENSOR: %s' % bits8(bits),
            'MOTOR L/R:',
            '%+3.0f / %+3.0f %%  X/Y' % (left, right)
        ]
        for lab, message in zip(self.labels, messages):
            lab.text = message


class CSVLogger:
    """microSD run logger: records in RAM while driving, writes CSV at stop.

    CircuitPython 10.2.1's bitbangio.SPI cannot write (OSError 5), so the SD
    card is driven by softspi.SoftSPI on the same pins. That SPI is too slow
    to write during the control loop, so each run is stored as packed binary
    samples in a preallocated buffer and written to /sd/run_NNN.csv when the
    run stops (motors are already stopped by then). Keep the robot powered
    until 'SD: saved ...' prints, or that run's data is lost.
    """
    _FMT = '<ffBBBffff'   # t, dt, state, bits, count, err, dist, left, right
    _SIZE = 27            # struct.calcsize(_FMT)
    _HEADER = ('t_s,dt_s,state,sensor_bits,active_count,error_mm,distance_mm,'
               'left_pct,right_pct,kp,ki,kd\n')

    def __init__(self):
        self.mounted = False
        self.file = None          # name of the run being recorded, else None
        self.error = None
        self.spi = None
        self.cs = None
        self.card = None
        self.vfs = None
        self.buffer = None
        self.count = 0
        self.full = False
        self._states = []
        if not cfg.ENABLE_SD_LOG:
            return

        stage = 'SPI pin setup'
        try:
            import storage
            import adafruit_sdcard
            import busio

            print('SD: initializing hardware SPI...')
            self.spi = busio.SPI(
                pin(cfg.SD_SCK),
                MOSI=pin(cfg.SD_MOSI),
                MISO=pin(cfg.SD_MISO)
            )

            stage = 'chip-select pin setup'
            self.cs = digitalio.DigitalInOut(pin(cfg.SD_CS))
            self.cs.switch_to_output(value=True)

            stage = 'SD card communication / initialization'
            print('SD: initializing SD card...') 
            self.card = adafruit_sdcard.SDCard(self.spi, self.cs)
            print('SD: card responded to SPI.')

            stage = 'FAT filesystem read'
            self.vfs = storage.VfsFat(self.card)

            stage = '/sd mount'
            storage.mount(self.vfs, '/sd')
            self.mounted = True

            stage = 'RAM log buffer allocation'
            self.buffer = bytearray(cfg.LOG_MAX_SAMPLES * self._SIZE)
            print('microSD mounted at /sd; RAM buffer holds %d samples (%.0f s)'
                  % (cfg.LOG_MAX_SAMPLES, cfg.LOG_MAX_SAMPLES * cfg.LOG_PERIOD_S))
        except Exception as exc:
            self.error = repr(exc)
            print('microSD failed during %s: %s' % (stage, self.error))
            if self.mounted:
                try:
                    import storage
                    storage.umount('/sd')
                except Exception:
                    pass
                self.mounted = False
            self._release_spi()

    def _release_spi(self):
        for device_name in ('cs', 'spi'):
            obj = getattr(self, device_name, None)
            if obj is not None:
                try:
                    obj.deinit()
                except Exception as exc:
                    print('SD: could not release %s: %s' % (device_name, repr(exc)))
                setattr(self, device_name, None)

    def unmount(self):
        """Use after an isolated diagnostics test, not while robot logs run."""
        self.close()
        if self.mounted:
            import storage
            try:
                storage.umount('/sd')
            except Exception as exc:
                self.error = repr(exc)
                print('SD: unmount failed:', self.error)
                return False
            self.mounted = False
        self._release_spi()
        return True

    def start(self):
        """Pick the next free /sd/run_NNN.csv name and begin recording."""
        if not self.mounted or self.buffer is None:
            return False
        import os
        self.close()
        try:
            existing = os.listdir('/sd')
        except Exception as exc:
            self.error = repr(exc)
            return False
        for index in range(1, 1000):
            name = 'run_%03d.csv' % index
            if name not in existing:
                self.file = '/sd/' + name
                self.count = 0
                self.full = False
                self._states = []
                print('Logging (RAM, saved at stop):', self.file)
                return True
        self.error = 'no free run_NNN.csv name'
        return False

    def sample(self, t_s, dt_s, state, bits, count, error, distance, left, right):
        if self.file is None:
            return
        if self.count >= cfg.LOG_MAX_SAMPLES:
            if not self.full:
                self.full = True
                print('SD: RAM log full at %d samples; later data not kept.'
                      % self.count)
            return
        import struct
        try:
            code = self._states.index(state)
        except ValueError:
            self._states.append(state)
            code = len(self._states) - 1
        nan = float('nan')
        struct.pack_into(self._FMT, self.buffer, self.count * self._SIZE,
                         t_s, dt_s, code, bits & 0xFF, count,
                         nan if error is None else error,
                         nan if distance is None else distance,
                         left, right)
        self.count += 1

    def flush(self):
        """Nothing to do while driving; data is written in close()."""
        pass

    def close(self):
        """Write the recorded run to the SD card. Returns True on success.

        Never raises, so a card problem cannot crash robot_main.stop().
        """
        if self.file is None:
            return True
        name = self.file
        n = self.count
        self.file = None
        if n == 0:
            print('SD: no samples recorded; nothing saved.')
            return True
        import struct
        import time
        t_start = time.monotonic()
        print('SD: writing %d samples to %s (keep power on)...' % (n, name))
        gains = ',%.4f,%.4f,%.4f\n' % (cfg.KP, cfg.KI, cfg.KD)
        f = None
        try:
            f = open(name, 'w')
            f.write(self._HEADER)
            rows = []
            for i in range(n):
                t, dt, code, bits, cnt, err, dist, left, right = \
                    struct.unpack_from(self._FMT, self.buffer, i * self._SIZE)
                rows.append('%.3f,%.3f,%s,%02X,%d,%s,%s,%.1f,%.1f' % (
                    t, dt, self._states[code], bits, cnt,
                    '' if err != err else '%.2f' % err,
                    '' if dist != dist else '%.1f' % dist,
                    left, right))
                rows.append(gains)
                if len(rows) >= 64:
                    f.write(''.join(rows))
                    rows = []
            if rows:
                f.write(''.join(rows))
            f.close()
            f = None
            print('SD: saved %s (%d rows%s) in %.1f s' % (
                name, n, ', buffer was FULL' if self.full else '',
                time.monotonic() - t_start))
            return True
        except Exception as exc:
            self.error = repr(exc)
            print('SD: FAILED writing %s: %s' % (name, self.error))
            return False
        finally:
            if f is not None:
                try:
                    f.close()
                except Exception:
                    pass
