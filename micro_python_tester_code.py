# main.py - Raspberry Pi Pico
# Tango wheel encoder interface
from machine import Pin
import time
import sys
import select
import micropython
micropython.alloc_emergency_exception_buf(100)
left_count = 0
right_count = 0
left_a = Pin(2, Pin.IN, Pin.PULL_UP)
left_b = Pin(3, Pin.IN, Pin.PULL_UP)
right_a = Pin(4, Pin.IN, Pin.PULL_UP)
right_b = Pin(5, Pin.IN, Pin.PULL_UP)
led = Pin("LED", Pin.OUT)


# Encoder interrupts
def left_callback(pin):
    global left_count
    if left_b.value() == left_a.value():
        left_count += 1
    else:
        left_count -= 1


def right_callback(pin):
    global right_count
    if right_b.value() == right_a.value():
        right_count -= 1
    else:
        right_count += 1


left_a.irq(
    trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING,
    handler=left_callback
)
right_a.irq(
    trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING,
    handler=right_callback
)


# USB serial command interface
print("Starting encoder test")
print("Turn each wheel by hand. Press Ctrl+C to stop.")
while True:
    print(
    "Left:", left_count,
    " Right:", right_count,
    " | Pins:",
    left_a.value(),
    left_b.value(),
    right_a.value(),
    right_b.value()
    )
    led.toggle()
    time.sleep_ms(500)
