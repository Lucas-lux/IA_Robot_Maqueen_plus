# groupe 1 Lucas et Hugo
# CHASSE FLUIDE : avance ET tourne EN MEME TEMPS (controle unicycle continu)
#
# Boucle rapide, sans s'arreter pour tourner :
#   cmd_v = KP_DIST * distance              (avance)
#   cmd_w = SENS_TURN * KP_ANG * erreur_cap (rotation)
#   move(cmd_v, cmd_w)   ->  roue_g = v - w ; roue_d = v + w
#
# Le facteur cos(erreur) reduit l'avance quand on est mal oriente : le robot
# tourne d'abord, puis fonce en se realignant -> trajectoire en COURBE fluide.
# Il suit la balle en continu tant qu'il la voit.
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle ; B,x,y ; (T,<id>,x,y accepte)
#
# uflash microbit/chasse_balle_fluide.py
from microbit import *
import radio
import math

GROUP = 42
MY_ID = 4

# ---- reglages (memes conventions que test_unique, qui marche) ----
SENS_TURN = 1                      # -1 si le robot tourne du mauvais cote
ANGLE_SIGN = -1                    # sens de l'angle radio (-1 ou 1)
ANGLE_OFFSET_DEG = 0.0             # decalage fin (deg)

KP_DIST = 320                      # PWM par metre de distance
KP_ANG = 75                        # PWM par radian d'ecart de cap

VITESSE_MAX = 200                  # avance maxi
VITESSE_MAX_ROT = 100              # rotation maxi
VITESSE_MIN_FWD = 45               # avance mini (vaincre les frottements)
VITESSE_MIN_ROT = 38               # rotation mini en virage

STOP_DIST = 0.08                   # sous 8 cm on est sur la balle -> on attend
TIMEOUT_MS = 1200                  # sans donnees depuis 1.2 s -> stop
LOOP_MS = 30                       # cadence de commande

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_HW_MAX = 255

rx = ry = None
ra = 0.0
bx = by = None
last_pose = 0
last_ball = 0


def clamp(v, mini, maxi):
    if v < mini:
        return mini
    if v > maxi:
        return maxi
    return v


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def i2c_write(data):
    try:
        i2c.write(ADDR, bytearray(data))
    except OSError:
        pass


def _set_roue(reg, cmd):
    cmd = clamp(cmd, -V_HW_MAX, V_HW_MAX)
    if cmd >= 0:
        i2c_write([reg, FORWARD, int(cmd)])
    else:
        i2c_write([reg, BACKWARD, int(-cmd)])


def move(cmd_v, cmd_w):
    # modele unicycle : roue gauche = v - w ; roue droite = v + w
    _set_roue(DIR_LEFT, cmd_v - cmd_w)
    _set_roue(DIR_RIGHT, cmd_v + cmd_w)


def stop():
    i2c_write([0x00, 0, 0, 0, 0])


def maj_radio():
    # vide la file radio (NON bloquant) et garde la derniere pose + balle
    global rx, ry, ra, bx, by, last_pose, last_ball
    msg = radio.receive()
    while msg is not None:
        p = str(msg).strip().split(",")
        if len(p) >= 3:
            try:
                if p[0] == "R" and len(p) >= 5 and int(p[1]) == MY_ID:
                    rx = float(p[2])
                    ry = float(p[3])
                    ra = float(p[4])
                    last_pose = running_time()
                elif p[0] == "T" and len(p) >= 4 and int(p[1]) == MY_ID:
                    bx = float(p[2])
                    by = float(p[3])
                    last_ball = running_time()
                elif p[0] == "B" and len(p) >= 3:
                    bx = float(p[1])
                    by = float(p[2])
                    last_ball = running_time()
            except ValueError:
                pass
        msg = radio.receive()


# ==================== Programme (continu) ===========================
radio.config(group=GROUP, power=7)
radio.on()
stop()
display.clear()

while True:
    maj_radio()

    now = running_time()
    if rx is None or bx is None or (now - last_pose) > TIMEOUT_MS or (now - last_ball) > TIMEOUT_MS:
        stop()
        sleep(LOOP_MS)
        continue

    dx = bx - rx
    dy = by - ry
    dist = math.sqrt(dx * dx + dy * dy)

    # arrive sur la balle -> on ne bouge plus (on continue a la suivre si elle repart)
    if dist < STOP_DIST:
        stop()
        sleep(LOOP_MS)
        continue

    cap = math.radians(ANGLE_SIGN * ra + ANGLE_OFFSET_DEG)
    err = wrap(math.atan2(dy, dx) - cap)        # ecart de cap (rad)

    # --- AVANCE : proportionnelle a la distance, ponderee par l'alignement ---
    cmd_v = clamp(KP_DIST * dist, 0, VITESSE_MAX)
    f = math.cos(err)                            # 1 si aligne, 0 a 90 deg, <0 derriere
    if f < 0.0:
        f = 0.0
    cmd_v = cmd_v * f

    # --- ROTATION : proportionnelle a l'ecart de cap ---
    cmd_w = clamp(SENS_TURN * KP_ANG * err, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)

    # --- planchers anti-frottements ---
    if cmd_v > 1 and cmd_v < VITESSE_MIN_FWD:
        cmd_v = VITESSE_MIN_FWD
    if abs(err) > math.radians(6):
        if 0 <= cmd_w < VITESSE_MIN_ROT:
            cmd_w = VITESSE_MIN_ROT
        elif -VITESSE_MIN_ROT < cmd_w < 0:
            cmd_w = -VITESSE_MIN_ROT

    # avance + tourne EN MEME TEMPS
    move(cmd_v, cmd_w)
    sleep(LOOP_MS)
