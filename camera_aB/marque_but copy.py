# groupe 1 Lucas et Hugo
# MARQUER DANS LE BUT (droit) - se placer derriere la balle puis tirer.
#
# Idee :
#   - on connait les poteaux -> centre du but.
#   - point DERRIERE la balle = balle decalee a l'oppose du but, sur la ligne
#     but-balle. En foncant de ce point a travers la balle, elle part au but.
#   - le robot : se POSITIONNE en fluide sur ce point, s'ALIGNE vers le but,
#     puis ACCELERE a fond a travers la balle. Puis il recommence.
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle ; B,x,y ; (T,<id>,x,y accepte)
#
# uflash microbit/marque_but.py
from microbit import *
import radio
import math

GROUP = 42
MY_ID = 4

# ---- conventions calibrees (= chasse_balle_fluide, qui marche) ----
SENS_TURN = 1
ANGLE_SIGN = -1
ANGLE_OFFSET_DEG = 0.0

# ---- poteaux du terrain ----
BUT_HG = (-0.68, 0.13)             # haut gauche
BUT_BG = (-0.68, -0.30)            # bas gauche
BUT_HD = (0.70, 0.11)              # haut droite
BUT_BD = (0.70, -0.11)             # bas droite

# centre du but DROIT (on marque a droite pour l'instant)
GX = (BUT_HD[0] + BUT_BD[0]) / 2.0     # 0.70
GY = (BUT_HD[1] + BUT_BD[1]) / 2.0     # 0.00

# ---- gains / vitesses ----
KP_DIST = 320
KP_ANG = 75
VITESSE_MAX = 200
VITESSE_MAX_ROT = 100
VITESSE_MIN_FWD = 45
VITESSE_MIN_ROT = 38

# ---- geometrie du tir ----
RECUL = 0.18                       # distance du point derriere la balle (m)
POS_TOL = 0.07                     # arrive sur le point de placement (m)
REPOS_TOL = 0.14                   # si on derive au-dela -> on repositionne (m)
ANGLE_TOL = math.radians(12)       # aligne au but -> on tire
SHOOT_SPEED = 255                  # plein gaz
SHOOT_MS = 700                     # duree du tir

TIMEOUT_MS = 1200
LOOP_MS = 30

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_HW_MAX = 255

POSITION, ALIGNE, TIR = 0, 1, 2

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
    _set_roue(DIR_LEFT, cmd_v - cmd_w)
    _set_roue(DIR_RIGHT, cmd_v + cmd_w)


def stop():
    i2c_write([0x00, 0, 0, 0, 0])


def maj_radio():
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


def cap_robot():
    return math.radians(ANGLE_SIGN * ra + ANGLE_OFFSET_DEG)


# ==================== Programme =====================================
radio.config(group=GROUP, power=7)
radio.on()
stop()
display.clear()

etat = POSITION
shoot_start = 0

while True:
    maj_radio()

    now = running_time()
    if rx is None or bx is None or (now - last_pose) > TIMEOUT_MS or (now - last_ball) > TIMEOUT_MS:
        stop()
        etat = POSITION
        sleep(LOOP_MS)
        continue

    # ---- geometrie : direction balle -> but, et point derriere la balle ----
    gdx = GX - bx
    gdy = GY - by
    dgoal = math.sqrt(gdx * gdx + gdy * gdy)
    if dgoal < 0.05:
        stop()                       # balle deja dans le but
        sleep(LOOP_MS)
        continue
    ux = gdx / dgoal                 # vecteur unitaire balle -> but
    uy = gdy / dgoal
    px = bx - ux * RECUL             # point DERRIERE la balle (oppose au but)
    py = by - uy * RECUL

    cap = cap_robot()
    cap_tir = math.atan2(gdy, gdx)   # cap pour tirer (balle -> but)
    err_tir = wrap(cap_tir - cap)

    # distance / cap vers le point de placement
    ddx = px - rx
    ddy = py - ry
    dpos = math.sqrt(ddx * ddx + ddy * ddy)
    err_pos = wrap(math.atan2(ddy, ddx) - cap)

    # ============================ TIR =================================
    if etat == TIR:
        w = clamp(SENS_TURN * KP_ANG * err_tir, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
        move(SHOOT_SPEED, w)         # plein gaz vers le but, on tient le cap
        if now - shoot_start > SHOOT_MS:
            etat = POSITION
        sleep(LOOP_MS)
        continue

    # ========================= POSITION ==============================
    if etat == POSITION:
        v = clamp(KP_DIST * dpos, 0, VITESSE_MAX)
        f = math.cos(err_pos)
        if f < 0.0:
            f = 0.0
        v = v * f
        w = clamp(SENS_TURN * KP_ANG * err_pos, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
        if v > 1 and v < VITESSE_MIN_FWD:
            v = VITESSE_MIN_FWD
        if abs(err_pos) > math.radians(6):
            if 0 <= w < VITESSE_MIN_ROT:
                w = VITESSE_MIN_ROT
            elif -VITESSE_MIN_ROT < w < 0:
                w = -VITESSE_MIN_ROT
        move(v, w)
        if dpos < POS_TOL:
            etat = ALIGNE

    # ========================== ALIGNE ===============================
    elif etat == ALIGNE:
        # sur place : on s'oriente vers le but
        w = clamp(SENS_TURN * KP_ANG * err_tir, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
        if 0 <= w < VITESSE_MIN_ROT:
            w = VITESSE_MIN_ROT
        elif -VITESSE_MIN_ROT < w < 0:
            w = -VITESSE_MIN_ROT
        move(0, w)
        if dpos > REPOS_TOL:
            etat = POSITION          # on a derive -> on se replace
        elif abs(err_tir) < ANGLE_TOL:
            etat = TIR               # bien place ET aligne -> on tire
            shoot_start = now

    sleep(LOOP_MS)
