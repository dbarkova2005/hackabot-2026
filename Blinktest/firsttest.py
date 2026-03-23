from machine import Pin, PWM, I2C
from utime import sleep
import utime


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

# ── Config ────────────────────────────────────────────────────────────────────
TRIGGER_DISTANCE_MM   = 1000   # Fire when target is within this range (1 m)
SCAN_STEPS_PER_TICK   = 5      # Stepper steps to advance each scan tick
SCAN_RPM              = 40     # Speed of scanning rotation
SCAN_CLOCKWISE        = True   # Scanning direction

# Heuristic: how many degrees to pull the catapult arm back per metre of range.
# Closer target → smaller pull-back → gentler shot.
# At exactly 1 m (1000 mm) → 1.0 × BASE_PULLBACK_DEG
# At 0.5 m (500 mm)        → 0.5 × BASE_PULLBACK_DEG  (gentler)
# Clamp between MIN and MAX so servos don't over-travel.
BASE_PULLBACK_DEG = 90
MIN_PULLBACK_DEG  = 20
MAX_PULLBACK_DEG  = 160

# PINS
STEP_PIN = Pin(15, Pin.OUT)
DIR_PIN  = Pin(14, Pin.OUT)
EN_PIN   = Pin(13, Pin.OUT)
EN_PIN.value(1)


# ── VL53L0X ───────────────────────────────────────────────────────────────────

class VL53L0X:
    def __init__(self, i2c, address=_ADDRESS):
        self.i2c = i2c
        self.address = address
        self._stop_variable = 0
        utime.sleep_ms(100)
        self._init()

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

    def _init(self):
        mid = self._read8(_REG_ID)
        if mid != 0xEE:
            raise RuntimeError("VL53L0X not found, got 0x{:02X}".format(mid))

        self._set_bit(_REG_EXTSUP_HV, 0, True)
        self._write8(0x88, 0x00)
        self._write8(0x80, 0x01)
        self._write8(0xFF, 0x01)
        self._write8(0x00, 0x00)
        self._stop_variable = self._read8(0x91)
        self._write8(0x00, 0x01)
        self._write8(0xFF, 0x00)
        self._write8(0x80, 0x00)

        v = self._read8(_REG_MSRC_CONFIG)
        self._write8(_REG_MSRC_CONFIG, v | 0x12)
        self._write16(_REG_FINAL_RATE_RTN_LIMIT, int(0.1 * (1 << 7)))
        self._write8(_REG_SYSTEM_SEQUENCE, 0xFF)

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

        self._write8(_REG_INTERRUPT_GPIO, 0x04)
        self._set_bit(_REG_GPIO_MUX_ACTIVE_HIGH, 4, False)
        self._write8(_REG_INTERRUPT_CLEAR, 0x01)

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
        self._wait_clear(_REG_SYSRANGE_START, 0x01)
        self._wait_for(_REG_RESULT_INTERRUPT_STATUS, 0x07)
        mm = self._read16(_REG_RESULT_RANGE_STATUS + 10)
        self._write8(_REG_INTERRUPT_CLEAR, 0x01)
        return mm

    def ping(self):
        return self.read()


# ── Servo ─────────────────────────────────────────────────────────────────────

class Servo:
    def __init__(self, pin, min_us=1000, max_us=2000):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(50)
        self.min_us = min_us
        self.max_us = max_us

    def angle(self, degrees):
        degrees = max(0, min(180, degrees))
        us = self.min_us + (self.max_us - self.min_us) * degrees / 180
        duty = int(us / 20000 * 65535)
        self.pwm.duty_u16(duty)

    def off(self):
        self.pwm.duty_u16(0)


# ── Stepper ───────────────────────────────────────────────────────────────────

class Stepper:
    STEPS_PER_REV = 200

    def step_motor(self, steps, rpm=60, clockwise=True):
        EN_PIN.value(0)
        DIR_PIN.value(1 if clockwise else 0)
        steps_per_sec = (rpm * self.STEPS_PER_REV) / 60
        delay_us = int(1_000_000 / steps_per_sec / 2)
        for _ in range(steps):
            STEP_PIN.value(1)
            utime.sleep_us(delay_us)
            STEP_PIN.value(0)
            utime.sleep_us(delay_us)
        EN_PIN.value(1)


# ── OLED ──────────────────────────────────────────────────────────────────────

# class OLED_Screen:
#     def __init__(self, sda, scl):
#         self.i2c = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=400000)
#         self.initdraw()

#     def _oled(self):
#         return ssd1306.SSD1306_I2C(128, 32, self.i2c)

#     def initdraw(self):
#         oled = self._oled()
#         oled.fill(0)
#         oled.text("-" * 16, 0, 0, 1)
#         oled.text("Catapult", 0, 8, 1)
#         oled.text("Ready!", 0, 16, 1)
#         oled.text("-" * 16, 0, 24, 1)
#         oled.show()

#     def show_distance(self, distance_mm):
#         oled = self._oled()
#         oled.fill(0)
#         oled.text("Scanning...", 0, 0, 1)
#         oled.text(f"Dist: {distance_mm}mm", 0, 12, 1)
#         oled.show()

#     def show_state(self, line1, line2="", line3=""):
#         oled = self._oled()
#         oled.fill(0)
#         oled.text(line1[:16], 0, 0, 1)
#         if line2:
#             oled.text(line2[:16], 0, 12, 1)
#         if line3:
#             oled.text(line3[:16], 0, 24, 1)
#         oled.show()


def calc_pullback(distance_mm):
    # pulls back based on how i feel like it
    ratio = distance_mm / TRIGGER_DISTANCE_MM    
    degrees = BASE_PULLBACK_DEG * ratio
    return int(max(MIN_PULLBACK_DEG, min(MAX_PULLBACK_DEG, degrees)))


def fire_sequence(servo_arm, servo_latch, servo_door, distance_mm):
    """
    Full fire sequence:
      opendoor,windarm,latch,release
    """
    pullback_deg = calc_pullback(distance_mm)
    print(f"[FIRE] distance={distance_mm}mm  pullback={pullback_deg}°")

    # oled.show_state("LOADING", f"dist={distance_mm}mm", f"pull={pullback_deg}deg")
    print("LOADING", f"dist={distance_mm}mm", f"pull={pullback_deg}deg")
    servo_door.angle(90)          # open door
    utime.sleep_ms(3000)           # let ball roll in

    # oled.show_state("COCKING", f"pull={pullback_deg}deg")
    print("COCKING", f"pull={pullback_deg}deg")
    servo_arm.angle(pullback_deg) # wind arm back
    utime.sleep_ms(3000)

    # oled.show_state("LATCHING")
    print("LATCHING")
    servo_latch.angle(90)         # latch clicks into place
    utime.sleep_ms(3000)

    servo_arm.off()

    print("[FIRE] FIRE!")
    servo_latch.angle(0)          # release latch → arm springs forward
    utime.sleep_ms(5000)           # let arm complete swing

    print("done :)")
    servo_door.angle(0)           # close door
    utime.sleep_ms(3000)
    servo_latch.angle(0)          # latch fully open / neutral
    utime.sleep_ms(2000)
    servo_arm.angle(0)            # arm back to start
    utime.sleep_ms(4000)

    # Power off servos to not fry
    servo_arm.off()
    servo_latch.off()
    servo_door.off()

    print("[FIRE] sequence complete")



def main1():
    # init pins
    servo_arm   = Servo(pin=0)   # catapult arm
    servo_latch = Servo(pin=1)   # latch / trigger
    servo_door  = Servo(pin=2)   # ball-release door

    #oled    = OLED_Screen(sda=8, scl=9)
    stepper = Stepper()

  
    i2c = I2C(0, sda=Pin(20), scl=Pin(21), freq=400000)
    tof = VL53L0X(i2c)

    # Bring all servos to their resting positions
    servo_arm.angle(0)
    servo_latch.angle(0)
    servo_door.angle(0)
    utime.sleep_ms(500)
    servo_arm.off()
    servo_latch.off()
    servo_door.off()

    print("[MAIN] System ready — scanning...")
    # oled.show_state("SCANNING", "Waiting for", "target...")
    print("SCANNING", "Waiting for", "target...")


    COOLDOWN_MS = 3000   # ms to wait after a shot before scanning again

    while True:

        
        stepper.step_motor(SCAN_STEPS_PER_TICK, rpm=SCAN_RPM,
                           clockwise=SCAN_CLOCKWISE)

        distance = tof.read()
        print(f"[SCAN] {distance} mm")
        #oled.show_distance(distance)

  
        if distance <= TRIGGER_DISTANCE_MM:
            print(f"[LOCK] Target at {distance} mm — stopping scan")
            #oled.show_state("TARGET LOCKED", f"{distance}mm")
            utime.sleep_ms(200)   # brief pause so the OLED message is visible
            fire_sequence(servo_arm, servo_latch, servo_door, distance)
            print(f"[COOL] Cooling down {COOLDOWN_MS} ms")
            #oled.show_state("COOLDOWN", "Reloading...")
            utime.sleep_ms(COOLDOWN_MS)
            # Back to scanning
            print("[MAIN] Resuming scan")
            #oled.show_state("SCANNING", "Waiting for", "target...")



servo_arm   = Servo(pin=0)   # catapult arm
servo_door = Servo(pin=1)   # latch / trigger
servo_latch  = Servo(pin=2)   # ball-release door

#oled    = OLED_Screen(sda=8, scl=9)
# stepper = Stepper()


# i2c = I2C(0, sda=Pin(20), scl=Pin(21), freq=400000)
# tof = VL53L0X(i2c)

# Bring all servos to their resting positions
# utime.sleep(5000)
def launch():
    'arm'
    utime.sleep_ms(500)
    servo_arm.angle(68)
    utime.sleep_ms(800)
    'latch'
    utime.sleep_ms(500)
    servo_latch.angle(50)
    utime.sleep_ms(1000)

def reset():
    'arm'
    utime.sleep_ms(500)
    servo_arm.angle(110)
    utime.sleep_ms(100)
    'latch'
    utime.sleep_ms(500)
    servo_latch.angle(140)
    utime.sleep_ms(1000)

utime.sleep_ms(500)
servo_door.angle(68)
utime.sleep_ms(100)
# launch()
# reset()
# if __name__ == "__main__":
#     main()


# Sadly we did not get this in time to work!