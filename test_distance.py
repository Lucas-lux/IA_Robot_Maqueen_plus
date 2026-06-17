from microbit import *

ADDR = 0x10
LEFT = 0x00
RIGHT = 0x02
FORWARD = 1
BACKWARD = 2

# =========================================================
#  A CALIBRER (voir mode B plus bas) : impulsions par cm.
#  90 est une estimation de depart ; affine-la avec la regle.
# =========================================================
PULSES_PAR_CM = 90

# Pour la calibration : on roule ce nombre d'impulsions puis on mesure.
PULSES_CALIB = 9000


def _motor(reg, direction, speed):
    speed = max(0, min(240, speed))
    i2c.write(ADDR, bytes([reg, direction, speed]))


def avancer(speed=100):
    _motor(LEFT, FORWARD, speed)
    _motor(RIGHT, FORWARD, speed)


def stop():
    _motor(LEFT, FORWARD, 0)
    _motor(RIGHT, FORWARD, 0)


def lire_encodeurs():
    # renvoie (gauche, droite) en nombre d'impulsions
    i2c.write(ADDR, bytes([0x04]))
    data = i2c.read(ADDR, 4)
    gauche = data[0] << 8 | data[1]
    droite = data[2] << 8 | data[3]
    return gauche, droite


def rouler_pulses(cible, speed=100):
    # avance jusqu'a ce que la moyenne des 2 roues atteigne 'cible' impulsions
    g0, d0 = lire_encodeurs()       # baseline (pas besoin de reset materiel)
    avancer(speed)
    while True:
        g, d = lire_encodeurs()
        parcouru = ((g - g0) + (d - d0)) / 2
        if parcouru >= cible:
            break
        sleep(5)
    stop()


def avancer_cm(distance_cm, speed=100):
    rouler_pulses(distance_cm * PULSES_PAR_CM, speed)


# ===================== Programme =====================
# Bouton A : avancer d'EXACTEMENT 1 metre (100 cm)
# Bouton B : mode CALIBRATION (roule PULSES_CALIB impulsions puis stop)
display.show(Image.ARROW_E)

while True:
    if button_a.is_pressed():
        display.show(Image.ARROW_N)
        avancer_cm(100, speed=100)     # 1 metre
        display.show(Image.YES)
        sleep(1500)
        display.show(Image.ARROW_E)

    elif button_b.is_pressed():
        display.show(Image.DIAMOND)
        rouler_pulses(PULSES_CALIB, speed=80)
        display.show(Image.SQUARE)     # mesure la distance reelle a la regle !
        sleep(2000)
        display.show(Image.ARROW_E)

    sleep(50)
