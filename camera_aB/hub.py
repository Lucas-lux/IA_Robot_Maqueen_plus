# groupe 1 Lucas et Hugo
# Carte hub : relaie toutes les commandes série vers la radio.
#
# pip install uflash
# uflash microbit/hub.py
from microbit import *
import radio

GROUP = 42
IMG_W = 640
IMG_H = 480

uart.init(baudrate=115200)
radio.config(group=GROUP, power=7)
radio.on()

buffer = ""
ball = None

while True:
    if uart.any():
        buffer += str(uart.read(), "UTF-8")
        while "\n" in buffer:
            line, buffer = buffer.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            radio.send(line)
            parts = line.split(",")
            if len(parts) >= 3 and parts[0] == "B":
                x, y = int(parts[1]), int(parts[2])
                col = min(4, max(0, x * 5 // IMG_W))
                row = min(4, max(0, y * 5 // IMG_H))
                ball = (col, row)

    if ball:
        display.clear()
        display.set_pixel(ball[0], ball[1], 9)
