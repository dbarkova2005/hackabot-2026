from machine import Pin, PWM, I2C
from utime import sleep
import utime
import ssd1306


_ADDRESS = 0x29

# Registers
_REG_ID                         = 0xC0
_REG_EXTSUP_HV                  = 0x89
_REG_MSRC_CONFIG                = 0x60
_REG_FINAL_RATE_RTN_LIMIT       = 0x44
_REG_SYSTEM_SEQUENCE            = 0x01
_REG_SPAD_ENABLES               = 0xB0
_REG_SPAD_REF_START             = 0x4F
_REG_SPAD_NUM_REQUESTED         = 0x4E
_REG_REF_EN_START_SELECT        = 0xB6
_REG_INTERRUPT_GPIO             = 0x0A
_REG_INTERRUPT_CLEAR            = 0x0B
_REG_GPIO_MUX_ACTIVE_HIGH       = 0x84
_REG_RESULT_INTERRUPT_STATUS    = 0x13
_REG_RESULT_RANGE_STATUS        = 0x14
_REG_SYSRANGE_START             = 0x00
_REG_OSC_CALIBRATE              = 0xF8
_REG_MEASURE_PERIOD             = 0x04

# PINS
STEP_PIN = Pin(15, Pin.OUT)
DIR_PIN  = Pin(14, Pin.OUT)
EN_PIN = Pin(13, Pin.OUT)
EN_PIN.value(1)


class VL53L0X:
    def __init__(self, i2c, address=_ADDRESS):
        self.i2c = i2c
        self.address = address
        self._stop_variable = 0
        utime.sleep_ms(100)
        self._init()

    # ── low level read/write ──────────────────────────────────────────────

    def _read(self, reg, nbytes=1):
        self.i2c.writeto(self.address, bytes([reg]))
        return self.i2c.readfrom(self.address, nbytes)

    def _write(self, reg, *bytes_):
        self.i2c.writeto(self.address, bytes([reg] + list(bytes_)))

    def _read8(self, reg):
        return self._read(reg, 1)[0]

    def _write8(self, reg, val):
        self._write(reg, val & 0xFF)

    def _read16(self, reg):
        d = self._read(reg, 2)
        return (d[0] << 8) | d[1]

    def _write16(self, reg, val):
        self._write(reg, (val >> 8) & 0xFF, val & 0xFF)

    def _set_bit(self, reg, bit, value):
        v = self._read8(reg)
        if value:
            v |= (1 << bit)
        else:
            v &= ~(1 << bit)
        self._write8(reg, v)

    # ── wait helpers ──────────────────────────────────────────────────────

    def _wait_for(self, reg, mask, timeout_ms=1000):
        start = utime.ticks_ms()
        while not (self._read8(reg) & mask):
            if utime.ticks_diff(utime.ticks_ms(), start) > timeout_ms:
                raise RuntimeError("VL53L0X timeout")
            utime.sleep_ms(1)

    def _wait_clear(self, reg, mask, timeout_ms=1000):
        start = utime.ticks_ms()
        while self._read8(reg) & mask:
            if utime.ticks_diff(utime.ticks_ms(), start) > timeout_ms:
                raise RuntimeError("VL53L0X timeout")
            utime.sleep_ms(1)

    # ── init sequence (straight from ST app note) ─────────────────────────

    def _init(self):
        # check model id
        mid = self._read8(_REG_ID)
        if mid != 0xEE:
            raise RuntimeError("VL53L0X not found, got 0x{:02X}".format(mid))

        # set 2v8 mode
        self._set_bit(_REG_EXTSUP_HV, 0, True)

        # set I2C standard mode
        self._write8(0x88, 0x00)
        self._write8(0x80, 0x01)
        self._write8(0xFF, 0x01)
        self._write8(0x00, 0x00)
        self._stop_variable = self._read8(0x91)
        self._write8(0x00, 0x01)
        self._write8(0xFF, 0x00)
        self._write8(0x80, 0x00)

        # disable SIGNAL_RATE_MSRC and SIGNAL_RATE_PRE_RANGE limit checks
        v = self._read8(_REG_MSRC_CONFIG)
        self._write8(_REG_MSRC_CONFIG, v | 0x12)

        # set final range signal rate limit to 0.1 MCPS (1/9.4 = 0.1)
        self._write16(_REG_FINAL_RATE_RTN_LIMIT, int(0.1 * (1 << 7)))

        self._write8(_REG_SYSTEM_SEQUENCE, 0xFF)

        # get SPAD info
        spad_count, is_aperture = self._get_spad_info()
        spad_map = bytearray(self._read(_REG_SPAD_ENABLES, 6))

        self._write8(0xFF, 0x01)
        self._write8(_REG_SPAD_REF_START, 0x00)
        self._write8(_REG_SPAD_NUM_REQUESTED, 0x2C)
        self._write8(0xFF, 0x00)
        self._write8(_REG_REF_EN_START_SELECT, 0xB4)

        spads_enabled = 0
        for i in range(48):
            if (i < 12 and is_aperture) or spads_enabled >= spad_count:
                spad_map[i // 8] &= ~(1 << (i % 8))
            elif spad_map[i // 8] & (1 << (i % 8)):
                spads_enabled += 1

        self._write(_REG_SPAD_ENABLES, *spad_map)

        # load tuning settings
        tuning = [
            0xFF,0x01, 0x00,0x00, 0xFF,0x00, 0x09,0x00,
            0x10,0x00, 0x11,0x00, 0x24,0x01, 0x25,0xFF,
            0x75,0x00, 0xFF,0x01, 0x4E,0x2C, 0x48,0x00,
            0x30,0x20, 0xFF,0x00, 0x30,0x09, 0x54,0x00,
            0x31,0x04, 0x32,0x03, 0x40,0x83, 0x46,0x25,
            0x60,0x00, 0x27,0x00, 0x50,0x06, 0x51,0x00,
            0x52,0x96, 0x56,0x08, 0x57,0x30, 0x61,0x00,
            0x62,0x00, 0x64,0x00, 0x65,0x00, 0x66,0xA0,
            0xFF,0x01, 0x22,0x32, 0x47,0x14, 0x49,0xFF,
            0x4A,0x00, 0xFF,0x00, 0x7A,0x0A, 0x7B,0x00,
            0x78,0x21, 0xFF,0x01, 0x23,0x34, 0x42,0x00,
            0x44,0xFF, 0x45,0x26, 0x46,0x05, 0x40,0x40,
            0x0E,0x06, 0x20,0x1A, 0x43,0x40, 0xFF,0x00,
            0x34,0x03, 0x35,0x44, 0xFF,0x01, 0x31,0x04,
            0x4B,0x09, 0x4C,0x05, 0x4D,0x04, 0xFF,0x00,
            0x44,0x00, 0x45,0x20, 0x47,0x08, 0x48,0x28,
            0x67,0x00, 0x70,0x04, 0x71,0x01, 0x72,0xFE,
            0x76,0x00, 0x77,0x00, 0xFF,0x01, 0x0D,0x01,
            0xFF,0x00, 0x80,0x01, 0x01,0xF8, 0xFF,0x01,
            0x8E,0x01, 0x00,0x01, 0xFF,0x00, 0x80,0x00,
        ]
        for i in range(0, len(tuning), 2):
            self._write8(tuning[i], tuning[i+1])

        # interrupt config
        self._write8(_REG_INTERRUPT_GPIO, 0x04)
        self._set_bit(_REG_GPIO_MUX_ACTIVE_HIGH, 4, False)
        self._write8(_REG_INTERRUPT_CLEAR, 0x01)

        # calibration
        self._write8(_REG_SYSTEM_SEQUENCE, 0x01)
        self._calibrate(0x40)
        self._write8(_REG_SYSTEM_SEQUENCE, 0x02)
        self._calibrate(0x00)
        self._write8(_REG_SYSTEM_SEQUENCE, 0xE8)

    def _get_spad_info(self):
        self._write8(0x80, 0x01)
        self._write8(0xFF, 0x01)
        self._write8(0x00, 0x00)
        self._write8(0xFF, 0x06)
        self._set_bit(0x83, 3, True)
        self._write8(0xFF, 0x07)
        self._write8(0x81, 0x01)
        self._write8(0x80, 0x01)
        self._write8(0x94, 0x6B)
        self._write8(0x83, 0x00)
        self._wait_for(0x83, 0xFF)
        self._write8(0x83, 0x01)
        value = self._read8(0x92)
        self._write8(0x81, 0x00)
        self._write8(0xFF, 0x06)
        self._set_bit(0x83, 3, False)
        self._write8(0xFF, 0x01)
        self._write8(0x00, 0x01)
        self._write8(0xFF, 0x00)
        self._write8(0x80, 0x00)
        return value & 0x7F, bool(value & 0x80)

    def _calibrate(self, vhv_init_byte):
        self._write8(_REG_SYSRANGE_START, 0x01 | vhv_init_byte)
        self._wait_for(_REG_RESULT_INTERRUPT_STATUS, 0x07)
        self._write8(_REG_INTERRUPT_CLEAR, 0x01)
        self._write8(_REG_SYSRANGE_START, 0x00)

    # ── public API ────────────────────────────────────────────────────────

    def read(self):
        """Single shot range reading in mm."""
        self._write8(0x80, 0x01)
        self._write8(0xFF, 0x01)
        self._write8(0x00, 0x00)
        self._write8(0x91, self._stop_variable)
        self._write8(0x00, 0x01)
        self._write8(0xFF, 0x00)
        self._write8(0x80, 0x00)
        self._write8(_REG_SYSRANGE_START, 0x01)

        # wait for start bit to clear
        self._wait_clear(_REG_SYSRANGE_START, 0x01)

        # wait for result
        self._wait_for(_REG_RESULT_INTERRUPT_STATUS, 0x07)

        mm = self._read16(_REG_RESULT_RANGE_STATUS + 10)
        self._write8(_REG_INTERRUPT_CLEAR, 0x01)
        return mm

    def ping(self):
        """Alias for read() for compatibility."""
        return self.read()

class Servo:
    """Simple servo driver for standard 50 Hz hobby servos.
    Red: power
    Orange: signal
    Brown: ground
    """

    def __init__(self, pin, min_us=1000, max_us=2000):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(50)       # 50 Hz = 20 ms period
        self.min_us = min_us
        self.max_us = max_us

    def angle(self, degrees):
        """Move servo to angle 0-180.
        us = microseconds/ pulsewidth
        duty cycle = % time on
        65536 since 16-bit resolution and 20000 us period"""
        degrees = max(0, min(180, degrees))  # clamp
        us = self.min_us + (self.max_us - self.min_us) * degrees / 180
        # Convert microseconds to 16-bit duty cycle
        # Period = 20000 us, duty16 = (us / 20000) * 65535
        duty = int(us / 20000 * 65535)
        self.pwm.duty_u16(duty)

    def off(self):
        """Release servo (stops holding position — saves power)."""
        self.pwm.duty_u16(0)


class Stepper:

    # The pins are hardcoded above

    STEPS_PER_REV = 200  # adjust for microstepping (e.g. 3200 for 1/16)
    def step_motor(self, steps, rpm=60, clockwise=True):
        """
        Move stepper a number of steps at given RPM.
        steps    : number of steps to move
        rpm      : rotational speed
        clockwise: True = CW, False = CCW
        """
        EN_PIN.value(0)  # enable driver (active LOW)
        DIR_PIN.value(1 if clockwise else 0)

        steps_per_sec = (rpm * self.STEPS_PER_REV) / 60
        delay_us = int(1_000_000 / steps_per_sec / 2)  # half period

        for _ in range(steps):
            STEP_PIN.value(1)
            utime.sleep_us(delay_us)
            STEP_PIN.value(0)
            utime.sleep_us(delay_us)

        EN_PIN.value(1)  # disable driver to reduce heat when idle

class OLED_Screen:

    def __init__(self, sda, scl):
        self.i2c = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=400000)

        display_x = 128
        display_y = 32

        display = ssd1306.SSD1306_I2C(display_x, display_y, self.i2c)

        # clear screen
        display.fill(0)

        # hello world
        display.text("-"*127, 0, 0, 1)
        display.text("Catapult", 0, 8, 1)
        display.text("Ready!", 0, 16, 1)
        display.text("-"*127, 0, 24, 1)

        display.show()
    
    def show_distance(self, distance_mm):
        oled = ssd1306.SSD1306_I2C(128, 64, self.i2c)
        oled.fill(0)
        oled.text(f'Dist: {distance_mm}mm', 0, 0)
        oled.show()


# –––––––––––––––––––––– CODE LOGIC –––––––––––––––––––––––

def spin_servo(servo):
    # small servos combe back to position
    servo.angle(0)           # arm to start position
    utime.sleep(0.5)
    servo.angle(90)          # swing to 90 degrees
    utime.sleep(0.5)
    servo.off()
    utime.sleep(0.5)

def print_stats():
    pass

def measure_distance():
    i2c = I2C(0, sda=Pin(20), scl=Pin(21), freq=400000)

    tof = VL53L0X(i2c)

    while True:
        print(tof.read(), "mm")
        utime.sleep_ms(500)

def catapult():
    step = Stepper()
    # Wind catapult arm back one full revolution at 30 RPM
    step.step_motor(200, rpm=30, clockwise=True)

    # Unwind (release)
    step.step_motor(200, rpm=60, clockwise=False)
    pass


# –––––––––––––––––––––– RUN CODE –––––––––––––––––––––––


if __name__ == "__main__":
    # ''' This is the test servo code'''
    # logic: spin until something in range, stop, then calculate how to shoot catapult, then fire
    servo_arm = Servo(pin=0)
    servo_latch = Servo(pin=1)
    servo_door = Servo(pin=2)

    oled = OLED_Screen(sda=20, scl=21)
    stepper = Stepper()

    i2c = I2C(0, sda=Pin(20), scl=Pin(21), freq=400000)
    tof = VL53L0X(i2c)


    # Can imagine will cause issiues when not reset
    servo_arm.angle(0)
    servo_latch.angle(0)
    servo_door.angle(0)
    utime.sleep_ms(500)
    servo_arm.off()
    servo_latch.off()
    servo_door.off()


    spin_servo(servo_arm)
    spin_servo(servo_latch)
    spin_servo(servo_door)

    catapult()

    measure_distance()



    print("Finished.")