"""SparkFun SEN-13582/SX1509 I2C sensor adapter, based on ZIP sensorbar.py.

Retains the source library's address, reset sequence, direction registers,
reading of register 0x11, and optional dark/light inversion. Corrects bus
locking and returns one atomic snapshot to avoid multiple I2C reads.
"""
import time
import board
import busio
import settings as cfg

class SensorBar:
    REG_RESET = 0x7D
    REG_INTERRUPT_MASK_A = 0x13
    REG_DIR_A = 0x0F
    REG_DIR_B = 0x0E
    REG_DATA_A = 0x11
    REG_DATA_B = 0x10

    def __init__(self, address=None, sda=None, scl=None):
        self.device_address = cfg.LINE_ADDRESS if address is None else address
        sda = getattr(board, 'GP' + str(cfg.LINE_SDA)) if sda is None else sda
        scl = getattr(board, 'GP' + str(cfg.LINE_SCL)) if scl is None else scl
        self.i2c = busio.I2C(scl, sda, frequency=100000)
        self.active_high = cfg.LINE_ACTIVE_HIGH
        self.reverse = cfg.REVERSE_SENSOR_ORDER
        self.span_mm = float(cfg.SENSOR_SPAN_MM)
        self.center_offset_mm = float(cfg.SENSOR_CENTER_OFFSET_MM)
        self.last_bar_raw_value = bytes((0,))
        self.last_bits = 0
        self.last_position_mm = None
        self.last_count = 0

    def _lock(self):
        started = time.monotonic()
        while not self.i2c.try_lock():
            if time.monotonic() - started > 0.3:
                raise RuntimeError('I2C bus busy')

    def _write(self, register, value):
        self._lock()
        try:
            self.i2c.writeto(self.device_address, bytes((register, value)))
        finally:
            self.i2c.unlock()

    def _read(self, register, size=1):
        buffer = bytearray(size)
        self._lock()
        try:
            self.i2c.writeto(self.device_address, bytes((register,)))
            self.i2c.readfrom_into(self.device_address, buffer)
        finally:
            self.i2c.unlock()
        return buffer

    def begin(self):
        self._lock()
        try:
            found = self.i2c.scan()
        finally:
            self.i2c.unlock()
        if self.device_address not in found:
            raise RuntimeError('Line sensor 0x%02X not found; I2C scan=%s' %
                               (self.device_address, [hex(x) for x in found]))
        self._write(self.REG_RESET, 0x12)
        self._write(self.REG_RESET, 0x34)
        time.sleep(0.010)
        # Match SparkFun's post-reset check (0xFF,0x00).
        found_default = self._read(self.REG_INTERRUPT_MASK_A, 2)
        if bytes(found_default) != b'\xff\x00':
            raise RuntimeError('SX1509 reset check failed: %r' % bytes(found_default))
        self._write(self.REG_DIR_A, 0xFF)
        self._write(self.REG_DIR_B, 0xFC)
        self._write(self.REG_DATA_B, 0x00)  # sensor LEDs/feedback ON
        return True

    def read(self):
        """Return (8-bit active sensor pattern, lateral_mm or None, count).

        For black tape active_high=True means an activated dark sensor is 1.
        bit 0 is +positive lateral position as in supplied SparkFun library.
        """
        raw_byte = self._read(self.REG_DATA_A)[0]
        raw_bits = raw_byte if self.active_high else (raw_byte ^ 0xFF)
        self.last_bar_raw_value = bytes((raw_bits,))
        self.last_bits = raw_bits
        count = 0
        total = 0.0
        pitch = self.span_mm / 7.0
        for index in range(8):
            if raw_bits & (1 << index):
                total += (3.5 - index) * pitch
                count += 1
        self.last_count = count
        if count == 0 or count > cfg.MAX_ACTIVE_SENSORS:
            self.last_position_mm = None
        else:
            lateral = total / count
            if self.reverse:
                lateral = -lateral
            self.last_position_mm = lateral - self.center_offset_mm
        return raw_bits, self.last_position_mm, count

    def get_raw(self):
        self.read()
        return self.last_bar_raw_value

    def get_position(self):
        self.read()
        return self.last_position_mm

    def deinit(self):
        self.i2c.deinit()
