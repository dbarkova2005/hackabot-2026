from machine import Pin, PWM
from utime import sleep
import utime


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


# Essential to not overheat stepping motor
EN_PIN   = Pin(13, Pin.OUT)
EN_PIN.value(1)


if __name__ == "__main__":
    # # ''' This is the test servo code'''
    # arm = Servo(pin=0)    # MG996R on GP16
    # # trigger = Servo(pin=17)  # MG90S on GP17
    # arm.angle(0)           # arm to start position
    # utime.sleep(0.5)
    # arm.angle(90)          # swing to 90 degrees
    # utime.sleep(0.5)
    # arm.angle(180)         # full swing — LAUNCH!
    # # utime.sleep(5)
    # # arm.angle(900)
    # arm.off()

    # ' LED code '
    # pin = Pin("LED", Pin.OUT)

    # print("LED starts flashing...")
    # while True:
    #     try:
    #         pin.toggle()
    #         sleep(1) # sleep 1sec
    #     except KeyboardInterrupt:
    #         break
    # pin.off()
    # print("Finished.")              



    print("Finished.")
