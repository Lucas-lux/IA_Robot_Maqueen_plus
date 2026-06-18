# groupe 1 Lucas et Hugo
# STRATEGIE + VOL + DECOINCAGE (marche arriere si bloque).
#
# Base sur strategie_vol.py. Ajout :
#   - DETECTION DE BLOCAGE : si le robot commande une AVANCE mais que sa
#     position (camera) ne bouge presque plus pendant STUCK_MS -> il est coince.
#   - DECOINCAGE : il fait une MARCHE ARRIERE en biais (cote alterne a chaque
#     fois) pour se degager, puis il reprend sa strategie.
#
# Robots : NOUS = id 4 ; ADVERSAIRE = id 8.  But attaque = DROIT.
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle ; B,x,y ; (T,<id>,x,y accepte)
#
# uflash microbit/strategie_decoince.py
from microbit import *
import radio
import math

GROUP = 42
MY_ID = 4
OPP_ID = 0

# ---- conventions calibrees ----
SENS_TURN = 1
ANGLE_SIGN = -1
ANGLE_OFFSET_DEG = 0.0

# ---- poteaux ----
BUT_HG = (-0.56, 0.11)
BUT_BG = (-0.58, -0.16)
BUT_HD = (0.58, 0.11)
BUT_BD = (0.58, -0.16)

GX = (BUT_HD[0] + BUT_BD[0]) / 2.0
GY = (BUT_HD[1] + BUT_BD[1]) / 2.0
GOAL_TOP = BUT_HD[1]
GOAL_BOT = BUT_BD[1]
GOAL_MARGE = 0.03

DGX = (BUT_HG[0] + BUT_BG[0]) / 2.0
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
CTRL_ENTER = 0.16
CTRL_EXIT = 0.26
RECUL_STEAL = 0.10
SIDE_OFFSET = 0.22
SWING_TOL = 0.10

# ---- decoincage (marche arriere) ----
STUCK_FWD = 60  # on ne juge "coince" que si on commande > 60 d'avance
STUCK_DIST = 0.05  # bouge de moins de 5 cm...
STUCK_MS = 1200  # ...pendant 1.2 s -> coince
ESCAPE_MS = 600  # duree de la marche arriere
ESCAPE_SPEED = 200  # vitesse de marche arriere
ESCAPE_TURN = 80  # virage pendant la marche arriere (pour se degager)

# ---- adversaire / general ----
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

last_v = 0.0  # derniere commande d'avance (pour la detection de blocage)
last_w = 0.0
ref_x = ref_y = None  # position de reference pour juger le deplacement
ref_t = 0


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
    global last_v, last_w
    last_v = cmd_v
    last_w = cmd_w
    _set_roue(DIR_LEFT, cmd_v - cmd_w)
    _set_roue(DIR_RIGHT, cmd_v + cmd_w)


def stop():
    global last_v, last_w
    last_v = 0.0
    last_w = 0.0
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


def coince(now):
    # vrai si on commande une AVANCE mais que la position ne change presque plus
    global ref_x, ref_y, ref_t
    if last_v <= STUCK_FWD:  # pas d'avance commandee -> on ne juge pas
        ref_x, ref_y, ref_t = rx, ry, now
        return False
    if ref_x is None:
        ref_x, ref_y, ref_t = rx, ry, now
        return False
    if hypot(rx, ry, ref_x, ref_y) > STUCK_DIST:
        ref_x, ref_y, ref_t = rx, ry, now  # on a bouge -> on rebaseline
        return False
    if now - ref_t > STUCK_MS:
        return True  # commande mais immobile -> coince
    return False


def choisir_visee(now):
    hauts = GOAL_TOP - GOAL_MARGE
    bas = GOAL_BOT + GOAL_MARGE
    cands = [(GX, hauts), (GX, GY), (GX, bas)]
    if not opp_visible(now):
        return GX, GY
    best = None
    best_clear = -1.0
    for ax, ay in cands:
        clear = dist_point_segment(ox, oy, bx, by, ax, ay)
        if clear > best_clear:
            best_clear = clear
            best = (ax, ay)
    return best


def aller_vers(tx, ty, now, vmax):
    cap = cap_robot()
    d = hypot(rx, ry, tx, ty)
    desired = math.atan2(ty - ry, tx - rx)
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
fonce = False
swung = False
opp_has = False
escape_until = 0  # tant que now < escape_until -> on se decoince
escape_dir = 1  # cote de la marche arriere (alterne)

while True:
    maj_radio()
    now = running_time()

    if (
        rx is None
        or bx is None
        or (now - last_pose) > TIMEOUT_MS
        or (now - last_ball) > TIMEOUT_MS
    ):
        stop()
        mode = ATTAQUE
        fonce = False
        swung = False
        escape_until = 0
        ref_x = ref_y = None
        sleep(LOOP_MS)
        continue

    # ---- DECOINCAGE en cours : marche arriere en biais ----
    if now < escape_until:
        move(-ESCAPE_SPEED, escape_dir * ESCAPE_TURN)
        display.show(Image.SAD)
        sleep(LOOP_MS)
        continue

    # ---- detection de blocage -> lancer le decoincage ----
    if coince(now):
        escape_until = now + ESCAPE_MS
        escape_dir = -escape_dir  # on alterne le cote a chaque fois
        ref_x = ref_y = None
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

    # direction balle -> but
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
        side_opp = (ox - bx) * perpx + (oy - by) * perpy
        s = -1.0 if side_opp >= 0 else 1.0
        latx = bx - ux * RECUL_STEAL + s * perpx * SIDE_OFFSET
        laty = by - uy * RECUL_STEAL + s * perpy * SIDE_OFFSET
        if swung:
            thx = bx + ux * THROUGH
            thy = by + uy * THROUGH
            aller_vers(thx, thy, now, SHOOT_SPEED)
            display.show(Image.SKULL)
            if along > PASSED:
                swung = False
        else:
            d = aller_vers(latx, laty, now, SHOOT_SPEED)
            display.show(Image.ARROW_E)
            if d < SWING_TOL:
                swung = True
        sleep(LOOP_MS)
        continue

    # ============================ DEFENSE =============================
    if mode == DEFENSE:
        tx = DGX + (bx - DGX) * DEF_FRAC
        ty = DGY + (by - DGY) * DEF_FRAC
        d = aller_vers(tx, ty, now, VITESSE_MAX)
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
        aller_vers(thx, thy, now, SHOOT_SPEED)
        display.show(Image.SQUARE)
    else:
        px = bx - ux * DERRIERE_LOIN
        py = by - uy * DERRIERE_LOIN
        aller_vers(px, py, now, VITESSE_MAX)
        display.show(Image.ARROW_N)

    sleep(LOOP_MS)
