# ======================================================================
#  TEST MARCHE ARRIERE - a flasher SUR LE ROBOT (Maqueen Plus V2)
#  Aucun clavier, aucune radio : on teste juste les moteurs.
#
#  Cycle en boucle :
#       AVANCE 1.5 s  (ecran ^)  ->  STOP 0.5 s  ->
#       RECULE 1.5 s  (ecran v)  ->  STOP 0.5 s  -> ...
#
#  -> Si AVANCE marche mais pas RECULE : le probleme est dans les moteurs
#     (cablage / registre I2C), PAS dans la telecommande.
#  -> Si les DEUX marchent : le robot sait reculer, le souci vient du PC.
#  Bouton A = arret.
# ======================================================================
from microbit import *

ADDR = 0x10
SPD_LEFT, SPD_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_MAX = 200


def _set_roue(reg, cmd):
    if cmd > V_MAX:
        cmd = V_MAX
    elif cmd < -V_MAX:
        cmd = -V_MAX
    if cmd >= 0:
        sens, v = FORWARD, int(cmd)
    else:
        sens, v = BACKWARD, int(-cmd)
    i2c.write(ADDR, bytes([reg, sens, v]))


def move(cmd_v, cmd_w):
    _set_roue(SPD_LEFT, cmd_v - cmd_w)
    _set_roue(SPD_RIGHT, cmd_v + cmd_w)


display.scroll("TEST")

while not button_a.is_pressed():
    # AVANCE
    display.show(Image.ARROW_N)
    move(150, 0)
    sleep(1500)

    # STOP
    display.show(Image.SQUARE_SMALL)
    move(0, 0)
    sleep(500)

    # RECULE
    display.show(Image.ARROW_S)
    move(-150, 0)
    sleep(1500)

    # STOP
    display.show(Image.SQUARE_SMALL)
    move(0, 0)
    sleep(500)

move(0, 0)
display.show(Image.NO)
