# main.py - Raspberry Pi Pico
# Tango wheel encoder interface
import machine
from machine import Pin
import time
import sys
import select
import micropython


micropython.alloc_emergency_exception_buf(100)
left_count = 0
right_count = 0
# Pins swapped so "left" matches the Maestro's left_wheel channel
left_a = Pin(4, Pin.IN, Pin.PULL_UP)
left_b = Pin(5, Pin.IN, Pin.PULL_UP)
right_a = Pin(2, Pin.IN, Pin.PULL_UP)
right_b = Pin(3, Pin.IN, Pin.PULL_UP)
led = Pin(25, Pin.OUT)


# Encoder interrupts
# Signs swapped along with the pins so forward still counts up on both wheels
def left_callback(pin):
    global left_count
    if left_b.value() == left_a.value():
        left_count -= 1
    else:
        left_count += 1

def right_callback(pin):
    global right_count
    if right_b.value() == right_a.value():
        right_count += 1
    else:
        right_count -= 1


left_a.irq(
trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING,
handler=left_callback
)


right_a.irq(
trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING,
handler=right_callback
)


# USB serial command interface
# USB serial command interface
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
command_buffer = ""
last_blink = time.ticks_ms()
print("starting")

while True:
    # Blink every half second without stopping encoder/USB handling
    now = time.ticks_ms()
    
    if time.ticks_diff(now, last_blink) >= 500:
        led.toggle()
        last_blink = now

# Read one available character, rather than waiting for a line
    if poll.poll(0):
        char = sys.stdin.read(1)
        
        if char in ("\n", "\r"):
            command = command_buffer.strip().upper()
            command_buffer = ""

            if command == "GET":
                irq_state = machine.disable_irq()
                l = left_count
                r = right_count
                machine.enable_irq(irq_state)
                print("L:{} R:{}".format(l, r))

            elif command == "RESET":
                irq_state = machine.disable_irq()
                left_count = 0
                right_count = 0
                machine.enable_irq(irq_state)
                print("OK")

            elif command == "PING":
                print("PONG")

            elif command:
                print("ERROR")

        elif char:
            command_buffer += char
    time.sleep_ms(1)
