# groupe 1 Lucas et Hugo
# STRATEGIE DE MATCH - marquer un max de buts en tenant compte de l'adversaire.
#
# Robots : NOUS = id 4 ; ADVERSAIRE = id 8.  But attaque = DROIT, but defendu = GAUCHE.
#
# Conditions (selon les positions) :
#   - ATTAQUE si on est (a peu pres) plus proche de la balle que l'adversaire,
#     sinon DEFENSE (on se place entre la balle et notre but pour bloquer).
#   - VISEE : on tire vers le cote du but le plus DEGAGE de l'adversaire.
#   - EVITEMENT : on contourne l'adversaire pendant le placement (dribble).
#   - TIR : place derriere la balle + aligne -> plein gaz a travers la balle.
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle ; B,x,y ; (T,<id>,x,y accepte)
#
# uflash microbit/strategie.py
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

# but ATTAQUE = droit ; but DEFENSE = gauche
GX = (BUT_HD[0] + BUT_BD[0]) / 2.0     # 0.58
GY = (BUT_HD[1] + BUT_BD[1]) / 2.0     # -0.025
GOAL_TOP = BUT_HD[1]                    # 0.11
GOAL_BOT = BUT_BD[1]                    # -0.16
GOAL_MARGE = 0.03                       # on vise un peu a l'interieur des poteaux

DGX = (BUT_HG[0] + BUT_BG[0]) / 2.0    # -0.57  (notre but)
DGY = (BUT_HG[1] + BUT_BG[1]) / 2.0    # -0.025

# ---- gains / vitesses ----
KP_DIST = 320
KP_ANG = 75
VITESSE_MAX = 200
VITESSE_MAX_ROT = 100
VITESSE_MIN_FWD = 45
VITESSE_MIN_ROT = 38

# ---- geometrie tir / placement ----
DERRIERE_LOIN = 0.34    # point d'approche, bien derriere la balle sur la ligne
THROUGH = 0.25          # on vise un point AU-DELA de la balle -> on la traverse
LAT_ENTER = 0.08        # ecart lateral a la ligne pour s'engager dans le tir (m)
LAT_EXIT = 0.16         # au-dela -> on a perdu la ligne, on se replace
BEHIND_ENTER = -0.02    # il faut etre derriere la balle (composante le long < ca)
PASSED = 0.06           # on a depasse la balle -> tir fini, on se replace
SHOOT_SPEED = 255       # plein gaz pour le tir

# ---- adversaire ----
AVOID_DIST = 0.30                       # on commence a esquiver sous 30 cm
DEF_FRAC = 0.35                         # placement defensif : 35% de notre but vers la balle

TIMEOUT_MS = 1200
OPP_TIMEOUT_MS = 1500
LOOP_MS = 30

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_HW_MAX = 255

ATTAQUE, DEFENSE = 0, 1
POSITION, ALIGNE, TIR = 0, 1, 2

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
    # renvoie (ax, ay) : le point du but le plus DEGAGE de l'adversaire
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
    # devie le cap souhaite pour contourner l'adversaire s'il est devant et proche
    if not opp_visible(now):
        return desired
    dop = hypot(rx, ry, ox, oy)
    if dop >= AVOID_DIST:
        return desired
    bearing_opp = math.atan2(oy - ry, ox - rx)
    diff = wrap(bearing_opp - desired)
    if abs(diff) > math.radians(55):
        return desired                       # adversaire pas sur notre route
    force = (1.0 - dop / AVOID_DIST) * (math.radians(55) - abs(diff))
    if diff >= 0:
        return desired - force               # adversaire a gauche -> on tire a droite
    return desired + force                    # adversaire a droite -> on tire a gauche


def aller_vers(tx, ty, now, eviter, vmax):
    # commande FLUIDE (avance + tourne) vers (tx, ty), avec evitement optionnel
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
fonce = False

while True:
    maj_radio()
    now = running_time()

    if rx is None or bx is None or (now - last_pose) > TIMEOUT_MS or (now - last_ball) > TIMEOUT_MS:
        stop()
        mode = ATTAQUE
        fonce = False
        sleep(LOOP_MS)
        continue

    d_us = hypot(rx, ry, bx, by)

    # ---- choix ATTAQUE / DEFENSE (avec hysteresis) ----
    if opp_visible(now):
        d_opp = hypot(ox, oy, bx, by)
        if mode == ATTAQUE and d_us > d_opp + 0.20:
            mode = DEFENSE
        elif mode == DEFENSE and d_us < d_opp + 0.05:
            mode = ATTAQUE
    else:
        mode = ATTAQUE

    # ============================ DEFENSE =============================
    if mode == DEFENSE:
        # se placer entre la balle et NOTRE but, face a la balle
        tx = DGX + (bx - DGX) * DEF_FRAC
        ty = DGY + (by - DGY) * DEF_FRAC
        d = aller_vers(tx, ty, now, True, VITESSE_MAX)
        if d < 0.08:
            tourner_vers_cap(math.atan2(by - ry, bx - rx))   # face a la balle
        display.show(Image.NO)
        fonce = False
        sleep(LOOP_MS)
        continue

    # ============================ ATTAQUE =============================
    # ligne de tir : balle -> point de but le plus degage de l'adversaire
    ax, ay = choisir_visee(now)
    gdx = ax - bx
    gdy = ay - by
    dgoal = math.sqrt(gdx * gdx + gdy * gdy)
    if dgoal < 0.05:
        stop()
        sleep(LOOP_MS)
        continue
    ux = gdx / dgoal                         # direction balle -> but
    uy = gdy / dgoal

    # position du robot par rapport a la balle, le long de la ligne et lateralement
    rbx = rx - bx
    rby = ry - by
    along = rbx * ux + rby * uy               # < 0 : on est DERRIERE la balle
    lat = rbx * (-uy) + rby * ux             # ecart lateral a la ligne (signe)

    # hysteresis : engage le tir quand on est derriere ET sur la ligne ;
    # relache quand on a depasse la balle ou trop devie.
    if fonce:
        if along > PASSED or abs(lat) > LAT_EXIT:
            fonce = False
    else:
        if along < BEHIND_ENTER and abs(lat) < LAT_ENTER:
            fonce = True

    if fonce:
        # FONCER vers un point AU-DELA de la balle (on la traverse vers le but).
        # Roule le long de la ligne -> s'aligne tout seul, ne rate plus la balle.
        thx = bx + ux * THROUGH
        thy = by + uy * THROUGH
        aller_vers(thx, thy, now, False, SHOOT_SPEED)
        display.show(Image.SQUARE)
    else:
        # se placer BIEN derriere la balle, sur la ligne (fluide + evitement)
        px = bx - ux * DERRIERE_LOIN
        py = by - uy * DERRIERE_LOIN
        aller_vers(px, py, now, True, VITESSE_MAX)
        display.show(Image.ARROW_N)

    sleep(LOOP_MS)
