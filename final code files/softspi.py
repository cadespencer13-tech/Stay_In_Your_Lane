"""Pure-Python SPI (mode 0) on any GPIO pins, built only on digitalio.

Why this exists: on CircuitPython 10.2.1 (rp2040) bitbangio.SPI.write()
raises OSError(5) on every pin/speed, so adafruit_sdcard cannot start.
This class offers the same calls adafruit_sdcard / adafruit_bus_device use
(try_lock, unlock, configure, write, readinto, write_readinto, deinit).

It is SLOW (a few kB/s), so the logger buffers a run in RAM and only
writes the CSV after the motors have stopped.
"""
import digitalio


class SoftSPI:
    def __init__(self, clock, MOSI, MISO):
        self._sck = digitalio.DigitalInOut(clock)
        self._sck.switch_to_output(value=False)
        self._mosi = digitalio.DigitalInOut(MOSI)
        self._mosi.switch_to_output(value=True)
        self._miso = digitalio.DigitalInOut(MISO)
        self._miso.switch_to_input(pull=digitalio.Pull.UP)
        self._locked = False

    # --- busio.SPI-compatible API -------------------------------------
    def try_lock(self):
        if self._locked:
            return False
        self._locked = True
        return True

    def unlock(self):
        self._locked = False

    def configure(self, baudrate=100000, polarity=0, phase=0, bits=8):
        # Speed is fixed by Python execution time; only mode 0 is supported.
        if polarity or phase or bits != 8:
            raise ValueError('SoftSPI supports mode 0, 8 bits only')

    def write(self, buffer, start=0, end=None):
        if end is None:
            end = len(buffer)
        sck = self._sck
        mosi = self._mosi
        for i in range(start, end):
            b = buffer[i]
            for m in (128, 64, 32, 16, 8, 4, 2, 1):
                mosi.value = b & m
                sck.value = True
                sck.value = False
        mosi.value = True

    def readinto(self, buffer, start=0, end=None, write_value=0):
        if end is None:
            end = len(buffer)
        sck = self._sck
        miso = self._miso
        mosi = self._mosi
        if write_value == 0xFF:
            mosi.value = True
            for i in range(start, end):
                r = 0
                for _ in range(8):
                    sck.value = True
                    r = (r << 1) | miso.value
                    sck.value = False
                buffer[i] = r
        else:
            for i in range(start, end):
                r = 0
                for m in (128, 64, 32, 16, 8, 4, 2, 1):
                    mosi.value = write_value & m
                    sck.value = True
                    r = (r << 1) | miso.value
                    sck.value = False
                buffer[i] = r
            mosi.value = True

    def write_readinto(self, buffer_out, buffer_in, out_start=0, out_end=None,
                       in_start=0, in_end=None):
        if out_end is None:
            out_end = len(buffer_out)
        if in_end is None:
            in_end = len(buffer_in)
        if out_end - out_start != in_end - in_start:
            raise ValueError('buffer slices must be of equal length')
        sck = self._sck
        miso = self._miso
        mosi = self._mosi
        for n in range(out_end - out_start):
            b = buffer_out[out_start + n]
            r = 0
            for m in (128, 64, 32, 16, 8, 4, 2, 1):
                mosi.value = b & m
                sck.value = True
                r = (r << 1) | miso.value
                sck.value = False
            buffer_in[in_start + n] = r
        mosi.value = True

    def deinit(self):
        for name in ('_sck', '_mosi', '_miso'):
            dev = getattr(self, name, None)
            if dev is not None:
                dev.deinit()
                setattr(self, name, None)
