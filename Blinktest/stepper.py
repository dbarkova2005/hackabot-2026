from machine import Pin
import utime

STEP_PIN = Pin(15, Pin.OUT)
DIR_PIN  = Pin(14, Pin.OUT)
EN_PIN   = Pin(13, Pin.OUT)  # add if your driver has one

STEPS_PER_REV = 200  # adjust for microstepping (e.g. 3200 for 1/16)

def step_motor(steps, rpm=60, clockwise=True):
    """
    Move stepper a number of steps at given RPM.
    steps    : number of steps to move
    rpm      : rotational speed
    clockwise: True = CW, False = CCW
    """
    EN_PIN.value(0)  # enable driver (active LOW)
    DIR_PIN.value(1 if clockwise else 0)

    steps_per_sec = (rpm * STEPS_PER_REV) / 60
    delay_us = int(1_000_000 / steps_per_sec / 2)  # half period

    for _ in range(steps):
        STEP_PIN.value(1)
        utime.sleep_us(delay_us)
        STEP_PIN.value(0)
        utime.sleep_us(delay_us)

    EN_PIN.value(1)  # disable driver to reduce heat when idle

# Wind catapult arm back one full revolution at 30 RPM
step_motor(200, rpm=30, clockwise=True)

# Unwind (release)
step_motor(200, rpm=60, clockwise=False)