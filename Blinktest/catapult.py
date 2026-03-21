from machine import Pin, PWM, I2C
from utime import sleep
import utime
# import ssd1306
import vl53lx0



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





# Create I2C bus on GP1 (SDA - data) and GP0 (SCL - clock)


