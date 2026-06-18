# groupe 1 Lucas et Hugo
# STRATEGIE + VOL DE BALLE - marquer, et ARRACHER la balle a l'adversaire.
#
# Robots : NOUS = id 4 ; ADVERSAIRE = id 8.  But attaque = DROIT, but defendu = GAUCHE.
#
# Modes (selon les positions) :
#   - VOL    : si l'adversaire CONTROLE la balle (il est tout pres d'elle).
#              -> on passe par un POINT LATERAL (cote libre, pour ne pas le
#                 percuter de face) puis on CHARGE MOTEUR A FOND a travers la
#                 balle pour la lui enlever.
#   - ATTAQUE: sinon, si on est (a peu pres) plus proche de la balle.
#              -> se placer derriere la balle, foncer a travers vers le but.
#   - DEFENSE: sinon -> se placer entre la balle et notre but.
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle ; B,x,y ; (T,<id>,x,y accepte)
#
# uflash microbit/strategie_vol.py
from microbit import *
import radio
import math

GROUP = 42
MY_ID = 4
OPP_ID = 8

# ---- conventions calibrees ----
SENS_TURN = 1
ANGLE_SIGN = -1
ANGLE_OFFSET_DEG = 0.0

# ---- poteaux ----
BUT_HG = (-0.56, 0.11)
BUT_BG = (-0.58, -0.16)
BUT_HD = (0.58, 0.11)
BUT_BD = (0.58, -0.16)

GX = (BUT_HD[0] + BUT_BD[0]) / 2.0     # 0.58  (but attaque)
GY = (BUT_HD[1] + BUT_BD[1]) / 2.0     # -0.025
GOAL_TOP = BUT_HD[1]
GOAL_BOT = BUT_BD[1]
GOAL_MARGE = 0.03

DGX = (BUT_HG[0] + BUT_BG[0]) / 2.0    # -0.57  (notre but)
DGY = (BUT_HG[1] + BUT_BG[1]) / 2.0

# ---- gains / vitesses ----
KP_DIST = 320
KP_ANG = 75
VITESSE_MAX = 200
VITESSE_MAX_ROT = 100
VITESSE_MIN_FWD = 45
VITESSE_MIN_ROT = 38

# ---- placement / tir (attaque) ----
DERRIERE_LOIN = 0.34
THROUGH = 0.25
LAT_ENTER = 0.08
LAT_EXIT = 0.16
BEHIND_ENTER = -0.02
PASSED = 0.06
SHOOT_SPEED = 255

# ---- vol de balle ----
CTRL_ENTER = 0.16          # adversaire a <16 cm de la balle -> il la controle
CTRL_EXIT = 0.26           # adversaire a >26 cm -> il l'a perdue
RECUL_STEAL = 0.10         # recul du point lateral (derriere la balle)
SIDE_OFFSET = 0.22         # decalage lateral du point d'approche (cote libre)
SWING_TOL = 0.10           # arrive sur le point lateral

# ---- adversaire / general ----
AVOID_DIST = 0.30
DEF_FRAC = 0.35
TIMEOUT_MS = 1200
OPP_TIMEOUT_MS = 1500
LOOP_MS = 30

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_HW_MAX = 255

ATTAQUE, DEFENSE, VOL = 0, 1, 2

rx = ry = None
ra = 0.0
bx = by = None
ox = oy = None
oa = 0.0
last_pose = last_ball = last_opp = 0


def clamp(v, mini, maxi):
    if v < mini:
        return mini
    if v > maxi:
        return maxi
    return v


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def hypot(ax, ay, bx2, by2):
    dx = bx2 - ax
    dy = by2 - ay
    return math.sqrt(dx * dx + dy * dy)


def dist_point_segment(px, py, ax, ay, bx2, by2):
    vx = bx2 - ax
    vy = by2 - ay
    wx = px - ax
    wy = py - ay
    c1 = vx * wx + vy * wy
    if c1 <= 0:
        return math.sqrt(wx * wx + wy * wy)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        dx = px - bx2
        dy = py - by2
        return math.sqrt(dx * dx + dy * dy)
    t = c1 / c2
    qx = ax + t * vx
    qy = ay + t * vy
    return math.sqrt((px - qx) ** 2 + (py - qy) ** 2)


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
    global rx, ry, ra, bx, by, ox, oy, oa, last_pose, last_ball, last_opp
    msg = radio.receive()
    while msg is not None:
        p = str(msg).strip().split(",")
        if len(p) >= 3:
            try:
                if p[0] == "R" and len(p) >= 5:
                    rid = int(p[1])
                    if rid == MY_ID:
                        rx = float(p[2])
                        ry = float(p[3])
                        ra = float(p[4])
                        last_pose = running_time()
                    elif rid == OPP_ID:
                        ox = float(p[2])
                        oy = float(p[3])
                        oa = float(p[4])
                        last_opp = running_time()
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


def opp_visible(now):
    return ox is not None and (now - last_opp) <= OPP_TIMEOUT_MS


def choisir_visee(now):
    hauts = GOAL_TOP - GOAL_MARGE
    bas = GOAL_BOT + GOAL_MARGE
    cands = [(GX, hauts), (GX, GY), (GX, bas)]
    if not opp_visible(now):
        return GX, GY
    best = None
    best_clear = -1.0
    for (ax, ay) in cands:
        clear = dist_point_segment(ox, oy, bx, by, ax, ay)
        if clear > best_clear:
            best_clear = clear
            best = (ax, ay)
    return best


def biais_evitement(desired, now):
    if not opp_visible(now):
        return desired
    dop = hypot(rx, ry, ox, oy)
    if dop >= AVOID_DIST:
        return desired
    bearing_opp = math.atan2(oy - ry, ox - rx)
    diff = wrap(bearing_opp - desired)
    if abs(diff) > math.radians(55):
        return desired
    force = (1.0 - dop / AVOID_DIST) * (math.radians(55) - abs(diff))
    if diff >= 0:
        return desired - force
    return desired + force


def aller_vers(tx, ty, now, eviter, vmax):
    cap = cap_robot()
    d = hypot(rx, ry, tx, ty)
    desired = math.atan2(ty - ry, tx - rx)
    if eviter:
        desired = biais_evitement(desired, now)
    err = wrap(desired - cap)
    v = clamp(KP_DIST * d, 0, vmax)
    f = math.cos(err)
    if f < 0.0:
        f = 0.0
    v = v * f
    w = clamp(SENS_TURN * KP_ANG * err, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
    if v > 1 and v < VITESSE_MIN_FWD:
        v = VITESSE_MIN_FWD
    if abs(err) > math.radians(6):
        if 0 <= w < VITESSE_MIN_ROT:
            w = VITESSE_MIN_ROT
        elif -VITESSE_MIN_ROT < w < 0:
            w = -VITESSE_MIN_ROT
    move(v, w)
    return d


def tourner_vers_cap(cap_cible):
    cap = cap_robot()
    err = wrap(cap_cible - cap)
    w = clamp(SENS_TURN * KP_ANG * err, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
    if 0 <= w < VITESSE_MIN_ROT:
        w = VITESSE_MIN_ROT
    elif -VITESSE_MIN_ROT < w < 0:
        w = -VITESSE_MIN_ROT
    move(0, w)
    return err


# ==================== Programme =====================================
radio.config(group=GROUP, power=7)
radio.on()
stop()
display.clear()

mode = ATTAQUE
fonce = False          # attaque : on traverse la balle
swung = False          # vol : on a atteint le point lateral
opp_has = False        # l'adversaire controle la balle

while True:
    maj_radio()
    now = running_time()

    if rx is None or bx is None or (now - last_pose) > TIMEOUT_MS or (now - last_ball) > TIMEOUT_MS:
        stop()
        mode = ATTAQUE
        fonce = False
        swung = False
        sleep(LOOP_MS)
        continue

    d_us = hypot(rx, ry, bx, by)

    # ---- l'adversaire controle-t-il la balle ? (hysteresis) ----
    if opp_visible(now):
        d_opp = hypot(ox, oy, bx, by)
        if not opp_has and d_opp < CTRL_ENTER:
            opp_has = True
        elif opp_has and d_opp > CTRL_EXIT:
            opp_has = False
    else:
        d_opp = 999.0
        opp_has = False

    # ---- choix du mode ----
    if opp_has:
        mode = VOL
    elif (not opp_visible(now)) or d_us <= d_opp + 0.10:
        mode = ATTAQUE
    else:
        mode = DEFENSE

    if mode != VOL:
        swung = False
    if mode != ATTAQUE:
        fonce = False

    # direction balle -> but (sert a l'attaque ET au vol)
    ax, ay = choisir_visee(now)
    gdx = ax - bx
    gdy = ay - by
    dgoal = math.sqrt(gdx * gdx + gdy * gdy)
    if dgoal < 0.05:
        stop()
        sleep(LOOP_MS)
        continue
    ux = gdx / dgoal
    uy = gdy / dgoal
    perpx = -uy
    perpy = ux
    along = (rx - bx) * ux + (ry - by) * uy
    lat = (rx - bx) * perpx + (ry - by) * perpy

    # ============================ VOL =================================
    if mode == VOL:
        # cote LIBRE = oppose a l'adversaire
        side_opp = (ox - bx) * perpx + (oy - by) * perpy
        s = -1.0 if side_opp >= 0 else 1.0
        latx = bx - ux * RECUL_STEAL + s * perpx * SIDE_OFFSET
        laty = by - uy * RECUL_STEAL + s * perpy * SIDE_OFFSET

        if swung:
            # CHARGE moteur a fond a travers la balle (on la balaie)
            thx = bx + ux * THROUGH
            thy = by + uy * THROUGH
            aller_vers(thx, thy, now, False, SHOOT_SPEED)
            display.show(Image.SKULL)
            if along > PASSED:
                swung = False            # balle traversee -> on recommence
        else:
            # passage par le point LATERAL (cote libre), moteur a fond
            d = aller_vers(latx, laty, now, False, SHOOT_SPEED)
            display.show(Image.ARROW_E)
            if d < SWING_TOL:
                swung = True
        sleep(LOOP_MS)
        continue

    # ============================ DEFENSE =============================
    if mode == DEFENSE:
        tx = DGX + (bx - DGX) * DEF_FRAC
        ty = DGY + (by - DGY) * DEF_FRAC
        d = aller_vers(tx, ty, now, True, VITESSE_MAX)
        if d < 0.08:
            tourner_vers_cap(math.atan2(by - ry, bx - rx))
        display.show(Image.NO)
        sleep(LOOP_MS)
        continue

    # ============================ ATTAQUE =============================
    if fonce:
        if along > PASSED or abs(lat) > LAT_EXIT:
            fonce = False
    else:
        if along < BEHIND_ENTER and abs(lat) < LAT_ENTER:
            fonce = True

    if fonce:
        thx = bx + ux * THROUGH
        thy = by + uy * THROUGH
        aller_vers(thx, thy, now, False, SHOOT_SPEED)
        display.show(Image.SQUARE)
    else:
        px = bx - ux * DERRIERE_LOIN
        py = by - uy * DERRIERE_LOIN
        aller_vers(px, py, now, True, VITESSE_MAX)
        display.show(Image.ARROW_N)

    sleep(LOOP_MS)
