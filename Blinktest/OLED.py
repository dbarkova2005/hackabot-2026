from machine import Pin, PWM, I2C
from utime import sleep
import utime
import ssd1306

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

def OLED_screen():

    # i2c = I2C(0, sda=Pin(0), scl=Pin(1), freq=400000)
    # print(i2c.scan(), "I2C devices found at:")  # should show [0x3C] for OLED display

    # # 128x64 pixel OLED at I2C address 0x3C
    # oled = ssd1306.SSD1306_I2C(128, 64, i2c)

    # oled.fill(0)               # clear screen (black)
    # oled.text('Catapult!', 0, 0)   # text, x, y
    # oled.text('Ready', 0, 16)
    # oled.show()                # push buffer to display


    sda = Pin(0) #GP0
    scl = Pin(1) #GP1

    i2c = I2C(0, scl=scl, sda=sda, freq=400000)

    display_x = 128
    display_y = 32

    display = ssd1306.SSD1306_I2C(display_x, display_y, i2c)

    # clear screen
    display.fill(0)

    # hello world
    display.text("-"*127, 0, 0, 1)
    display.text("Hello", 0, 8, 1)
    display.text("World!", 0, 16, 1)
    display.text("-"*127, 0, 24, 1)

    display.show()



if __name__ == "__main__":

    OLED_screen()

    # arm = Servo(pin=0)    # MG996R on GP16
    # # trigger = Servo(pin=17)  # MG90S on GP17
    # arm.angle(0)           # arm to start position
    # utime.sleep(0.5)
    # arm.angle(90)          # swing to 90 degrees
    # utime.sleep(0.5)
    # arm.angle(180)         # full swing — LAUNCH!
    # utime.sleep(0.5)
    # arm.angle(900)
    # arm.off()              



    print("Finished.")
