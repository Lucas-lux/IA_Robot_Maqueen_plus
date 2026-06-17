# ======================================================================
#  ROBOT TELECOMMANDE - PAIRE 2 (micro:bit "follower", SUR le Maqueen)
#  Identique a radio_robot.py MAIS sur group=43
#  -> n'ecoute QUE la telecommande de la paire 2 (radio_telecommande_p2.py).
#
#  Reutilise la couche bas niveau : _set_roue() + move(cmd_v, cmd_w).
#  Recoit "cmd_v,cmd_w" par radio et l'applique directement aux roues.
#  WATCHDOG : plus de message depuis TIMEOUT ms -> arret moteurs.
# ======================================================================
from microbit import *
import radio

# -------------------- Couche materielle -------------------------------
ADDR = 0x10
SPD_LEFT, SPD_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_MAX = 200                        # saturation finale par roue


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
    # modele unicycle : roue = avance +/- rotation
    _set_roue(SPD_LEFT, cmd_v - cmd_w)
    _set_roue(SPD_RIGHT, cmd_v + cmd_w)


# -------------------- Radio -------------------------------------------
radio.config(group=43, power=7)    # PAIRE 2 : group=43 (meme que sa telecommande)
radio.on()

TIMEOUT = 400                      # ms sans message -> arret de securite

# -------------------- Mouvement special : 360 sur place ---------------
SPIN_CODE = 1000                   # cmd_v sentinelle envoyee par la touche A
SPIN_W = 200                       # pleine vitesse de rotation (= V_MAX)
SPIN_MS = 900                      # duree d'un tour complet -> A CALIBRER !


def spin360():
    # toupie sur place pleine vitesse, puis arret net
    display.show(Image.DIAMOND)
    move(0, SPIN_W)                # cmd_v=0 -> rotation pure sur place
    sleep(SPIN_MS)
    move(0, 0)


last_rx = running_time()
display.show(Image.HAPPY)

while True:
    msg = radio.receive()
    if msg is not None:
        # message attendu : "cmd_v,cmd_w"
        if "," in msg:
            try:
                a, b = msg.split(",")
                cmd_v = int(a)
                cmd_w = int(b)
                if cmd_v == SPIN_CODE:        # touche A -> 360 sur place
                    spin360()
                else:
                    move(cmd_v, cmd_w)
                    if cmd_v == 0 and cmd_w == 0:
                        display.show(Image.SQUARE_SMALL)
                    else:
                        display.show(Image.ARROW_N if cmd_v >= 0
                                     else Image.ARROW_S)
                last_rx = running_time()
            except Exception:
                pass               # message malforme -> on ignore

    # WATCHDOG : plus de signal -> on coupe tout
    if running_time() - last_rx > TIMEOUT:
        move(0, 0)
        display.show(Image.NO)

    sleep(10)
