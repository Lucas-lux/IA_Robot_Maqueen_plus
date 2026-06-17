from microbit import *
import music

ADDR = 0x10        # adresse I2C du driver moteur Maqueen Plus
LEFT = 0x00        # registre moteur gauche
RIGHT = 0x02       # registre moteur droit
FORWARD = 1
BACKWARD = 2


def _motor(reg, direction, speed):
    # speed borne entre 0 et 240
    speed = max(0, min(240, speed))
    i2c.write(ADDR, bytes([reg, direction, speed]))


def avancer(speed=120):
    _motor(LEFT, FORWARD, speed)
    _motor(RIGHT, FORWARD, speed)


def reculer(speed=120):
    _motor(LEFT, BACKWARD, speed)
    _motor(RIGHT, BACKWARD, speed)


def tourner_gauche(speed=120):
    _motor(LEFT, BACKWARD, speed)
    _motor(RIGHT, FORWARD, speed)


def tourner_droite(speed=120):
    _motor(LEFT, FORWARD, speed)
    _motor(RIGHT, BACKWARD, speed)


def stop():
    _motor(LEFT, FORWARD, 0)
    _motor(RIGHT, FORWARD, 0)


# ---- Figures de danse ----

def shimmy(repet=6):
    # Tremblement gauche/droite rapide
    for i in range(repet):
        tourner_gauche(150)
        display.show(Image.ARROW_W)
        sleep(180)
        tourner_droite(150)
        display.show(Image.ARROW_E)
        sleep(180)
    stop()


def pirouette(sens="droite", duree=1500):
    # Tour complet sur soi-meme
    if sens == "droite":
        tourner_droite(160)
    else:
        tourner_gauche(160)
    for img in (Image.CLOCK12, Image.CLOCK3, Image.CLOCK6, Image.CLOCK9):
        display.show(img)
        sleep(duree // 4)
    stop()


def pulsations(repet=4):
    # Coups avant / arriere saccades
    for i in range(repet):
        avancer(170)
        display.show(Image.ARROW_N)
        sleep(250)
        reculer(170)
        display.show(Image.ARROW_S)
        sleep(250)
    stop()


def coeur_clignote(repet=3):
    stop()
    for i in range(repet):
        display.show(Image.HEART)
        sleep(250)
        display.clear()
        sleep(150)


# ---- Lancement : musique de fond en boucle + choregraphie ----
music.set_tempo(bpm=160)
music.play(music.ENTERTAINER, wait=False, loop=True)   # joue en arriere-plan

display.scroll("3 2 1 GO")

while True:
    shimmy(6)              # 1) tremblement
    pulsations(4)          # 2) avant/arriere
    pirouette("droite")    # 3) pirouette a droite
    shimmy(4)
    pirouette("gauche")    # 4) pirouette a gauche
    coeur_clignote(3)      # 5) pose finale
