import RPi.GPIO as GPIO
import time

FORWARD = 17
REVERSE = 27
LEFT    = 22
RIGHT   = 23

_PINS = [FORWARD, REVERSE, LEFT, RIGHT]


def setup():
    GPIO.setmode(GPIO.BCM)
    for pin in _PINS:
        GPIO.setup(pin, GPIO.IN)  # all released


def _press(pin):
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)


def _release(pin):
    GPIO.setup(pin, GPIO.IN)


def forward():
    _press(FORWARD)

def reverse():
    _press(REVERSE)

def turn_left():
    """Turn left while moving forward."""
    _press(FORWARD)
    _press(LEFT)

def turn_right():
    """Turn right while moving forward."""
    _press(FORWARD)
    _press(RIGHT)

def stop():
    for pin in _PINS:
        _release(pin)


def cleanup():
    stop()
    GPIO.cleanup()
