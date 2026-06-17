# ======================================================================
#  TELECOMMANDE (micro:bit "leader", SANS robot)
#  - On incline la carte : avant/arriere -> vitesse, gauche/droite -> tourne
#  - Bouton A : ARRET d'urgence (envoie 0,0)
#  - Bouton B : "deadman" -> il faut le MAINTENIR pour que le robot bouge
#                (securite : on lache -> le robot s'arrete)
#  Protocole : on envoie une chaine "cmd_v,cmd_w"  (ex: "120,-40")
# ======================================================================
from microbit import *
import radio

radio.config(group=42, power=7)   # meme group=42 que le robot
radio.on()

V_MAX = 180        # vitesse avant/arriere maxi envoyee
W_MAX = 90         # rotation maxi envoyee
PERIODE = 50       # ms entre deux envois (~20 Hz)

display.show(Image.ARROW_W)       # pret

t_prev = running_time()

while True:
    # --- lecture inclinaison (en milli-g, ~ -1000..1000) ---
    ax = accelerometer.get_x()    # gauche(-)/droite(+)
    ay = accelerometer.get_y()    # avant(-)/arriere(+)

    # avancer = pencher vers l'AVANT -> ay negatif -> on inverse le signe
    cmd_v = int(-ay / 1000.0 * V_MAX)
    cmd_w = int(-ax / 1000.0 * W_MAX)   # signe inverse : corrige gauche/droite

    # zone morte : a plat, on ne bouge pas (evite la derive du capteur)
    if abs(cmd_v) < 25:
        cmd_v = 0
    if abs(cmd_w) < 20:
        cmd_w = 0

    # --- securites ---
    if button_a.is_pressed():            # arret d'urgence prioritaire
        cmd_v, cmd_w = 0, 0
        display.show(Image.NO)
    elif not button_b.is_pressed():      # deadman : B non maintenu -> stop
        cmd_v, cmd_w = 0, 0
        display.show(Image.SQUARE_SMALL)
    else:
        display.show(Image.ARROW_N if cmd_v >= 0 else Image.ARROW_S)

    # --- envoi a cadence fixe ---
    t = running_time()
    if t - t_prev >= PERIODE:
        t_prev = t
        radio.send(str(cmd_v) + "," + str(cmd_w))
