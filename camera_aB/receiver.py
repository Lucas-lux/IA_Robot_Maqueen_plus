# groupe 1 Lucas et Hugo
# Robot receveur : affiche la position de la balle sur la matrice 5x5.
#
# pip install uflash
# uflash microbit/receiver.py
from microbit import *
import radio

GROUP = 42
IMG_W = 640
IMG_H = 480

radio.config(group=GROUP, power=7)
radio.on()

ball = None

while True:
    msg = radio.receive()
    if msg is not None:
        parts = str(msg).split(",")
        if len(parts) >= 3 and parts[0] == "B":
            x, y = int(parts[1]), int(parts[2])
            col = min(4, max(0, x * 5 // IMG_W))
            row = min(4, max(0, y * 5 // IMG_H))
            ball = (col, row)

    if ball:
        display.clear()
        display.set_pixel(ball[0], ball[1], 9)
