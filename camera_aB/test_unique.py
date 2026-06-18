# groupe 1 Lucas et Hugo
# TEST UNIQUE (one-shot) - cap = angle du marqueur + decalage fixe
#
#   1) on lit UNE FOIS la position voiture + balle + angle marqueur ;
#   2) cap reel = angle_marqueur + ANGLE_OFFSET_DEG (le marqueur est decale
#      d'environ 180 deg par rapport a l'avant du robot) ;
#   3) on calcule l'angle a tourner et la distance ;
#   4) on AFFICHE le plan (A<deg> D<cm>) ;
#   5) on TOURNE puis on AVANCE vers la balle ;
#   6) on S'ARRETE (YES).
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle ; B,x,y ; (T,<id>,x,y accepte)
#
# uflash microbit/test_unique.py
from microbit import *
import radio
import math

GROUP = 42
MY_ID = 4

# ---- reglages ----
SENS_TURN = 1  # -1 si le robot tourne du mauvais cote
L = 0.085  # largeur de voie (gain de rotation)
# L'angle radio (marqueur, repere image y-bas) tourne a l'INVERSE des positions
# (repere y-haut) -> on inverse son signe. Si l'erreur reapparait selon
# l'orientation, c'est ce signe ; sinon ajuste juste l'offset.
ANGLE_SIGN = -1  # sens de l'angle radio (-1 ou 1)
ANGLE_OFFSET_DEG = 0.0  # decalage fin (deg) pour annuler le residuel

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
ENCODERS = 0x04
FORWARD, BACKWARD = 1, 2

R = 0.0215
M_PAR_IMP = (2 * math.pi * R) / 78.0
V_MAX = 200

KP_D = 1100.0
KI_D = 2000.0
KD_D = 180.0
ID_MAX = 0.06
ID_ZONE = 0.05
VMIN_D = 45
VCMD_D_MAX = 200
ZM_DIST = 0.010
REVEIL_DIST = 0.015

KP_A = 250.0
KI_A = 300.0
KD_A = 200.0
IA_MAX = 0.06
IA_ZONE = math.radians(6.0)
VCMD_A_MAX = 80
SLEW_A = 300.0
DFILT_A = 0.8

TOL_ANGLE = math.radians(3.0)
SETTLE_N = 3
SEG_TIMEOUT_MS = 8000

TOURNE, AVANCE, FINI = 0, 1, 2

x = y = angle = distance = 0.0
cible_angle = 0.0
cible_dist = 0.0
etat = TOURNE
settle = 0
gp = dp = 0
ed_prev = 0.0
integ_d = 0.0
en_butee = False
ea_prev = 0.0
integ_a = 0.0
cmdw_prev = 0.0
derivA_filt = 0.0


def lire(reg, n):
    try:
        i2c.write(ADDR, bytes([reg]))
        return i2c.read(ADDR, n)
    except OSError:
        return None


def lire_encodeurs():
    d = lire(ENCODERS, 4)
    if d is None or len(d) < 4:
        return None
    return (d[0] << 8 | d[1], d[2] << 8 | d[3])


def signe_roue(reg):
    d = lire(reg, 1)
    if d is None:
        return 0
    if d[0] == FORWARD:
        return 1
    if d[0] == BACKWARD:
        return -1
    return 0


def delta16(c, p):
    return ((c - p + 32768) % 65536) - 32768


def _set_roue(reg, cmd):
    if cmd > V_MAX:
        cmd = V_MAX
    elif cmd < -V_MAX:
        cmd = -V_MAX
    if cmd >= 0:
        sens, v = FORWARD, int(cmd)
    else:
        sens, v = BACKWARD, int(-cmd)
    try:
        i2c.write(ADDR, bytes([reg, sens, v]))
    except OSError:
        pass


def move(cmd_v, cmd_w):
    _set_roue(DIR_LEFT, cmd_v - cmd_w)
    _set_roue(DIR_RIGHT, cmd_v + cmd_w)


def stop():
    move(0, 0)


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def update_pos():
    global gp, dp, x, y, angle, distance
    enc = lire_encodeurs()
    if enc is None:
        return
    g, d = enc
    dg = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    dd = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d
    dist_g = dg * M_PAR_IMP
    dist_d = dd * M_PAR_IMP
    d_centre = (dist_g + dist_d) / 2.0
    d_angle = (dist_d - dist_g) / L
    x += d_centre * math.cos(angle + d_angle / 2.0)
    y += d_centre * math.sin(angle + d_angle / 2.0)
    angle += d_angle
    distance += d_centre


def pid_avance(dt, actif):
    global ed_prev, integ_d, en_butee
    err_d = cible_dist - distance
    if not actif:
        integ_d = 0.0
        ed_prev = err_d
        return 0.0, err_d
    if en_butee:
        if abs(err_d) > REVEIL_DIST:
            en_butee = False
    elif abs(err_d) < ZM_DIST:
        en_butee = True
    if en_butee:
        integ_d = 0.0
        ed_prev = err_d
        return 0.0, err_d
    if abs(err_d) < ID_ZONE:
        integ_d += err_d * dt
        integ_d = max(-ID_MAX, min(ID_MAX, integ_d))
    else:
        integ_d = 0.0
    deriv_d = (err_d - ed_prev) / dt if dt > 0 else 0.0
    ed_prev = err_d
    cmd_v = KP_D * err_d + KI_D * integ_d + KD_D * deriv_d
    cmd_v = max(-VCMD_D_MAX, min(VCMD_D_MAX, cmd_v))
    if 0 < cmd_v < VMIN_D:
        cmd_v = VMIN_D
    elif -VMIN_D < cmd_v < 0:
        cmd_v = -VMIN_D
    return cmd_v, err_d


def pid_rotation(dt):
    global ea_prev, integ_a, cmdw_prev, derivA_filt
    err_a = wrap(cible_angle - angle)
    if abs(err_a) < IA_ZONE:
        integ_a += err_a * dt
        integ_a = max(-IA_MAX, min(IA_MAX, integ_a))
    else:
        integ_a = 0.0
    deriv_a = (err_a - ea_prev) / dt if dt > 0 else 0.0
    derivA_filt = DFILT_A * derivA_filt + (1.0 - DFILT_A) * deriv_a
    ea_prev = err_a
    cmd_w = KP_A * err_a + KI_A * integ_a + KD_A * derivA_filt
    cmd_w = max(-VCMD_A_MAX, min(VCMD_A_MAX, cmd_w))
    dmax = SLEW_A * dt
    if cmd_w > cmdw_prev + dmax:
        cmd_w = cmdw_prev + dmax
    elif cmd_w < cmdw_prev - dmax:
        cmd_w = cmdw_prev - dmax
    cmdw_prev = cmd_w
    return cmd_w, err_a


def aller_a(angle_rel, dist_m):
    global x, y, angle, distance, cible_angle, cible_dist, etat, settle
    global ed_prev, ea_prev, integ_d, integ_a, en_butee, cmdw_prev, derivA_filt, gp, dp
    x = y = angle = distance = 0.0
    cible_angle = angle_rel
    cible_dist = 0.0
    etat = TOURNE
    settle = 0
    ed_prev = 0.0
    ea_prev = wrap(angle_rel)
    integ_d = integ_a = 0.0
    en_butee = False
    cmdw_prev = 0.0
    derivA_filt = 0.0
    enc = lire_encodeurs()
    if enc is not None:
        gp, dp = enc
    t_prev = running_time()
    t_start = t_prev
    while etat != FINI:
        t = running_time()
        dt = (t - t_prev) / 1000.0
        t_prev = t
        if dt <= 0:
            dt = 0.001
        update_pos()
        cmd_v, err_d = pid_avance(dt, etat == AVANCE)
        cmd_w, err_a = pid_rotation(dt)
        move(cmd_v, cmd_w)
        if etat == TOURNE:
            if abs(err_a) < TOL_ANGLE:
                settle += 1
                if settle >= SETTLE_N:
                    distance = 0.0
                    cible_dist = dist_m
                    en_butee = False
                    settle = 0
                    etat = AVANCE
            else:
                settle = 0
        elif etat == AVANCE:
            if en_butee:
                etat = FINI
        if running_time() - t_start > SEG_TIMEOUT_MS:
            etat = FINI
        sleep(10)
    stop()


def lire_snapshot(window_ms):
    rx = ry = ra = None
    bx = by = None
    t0 = running_time()
    while running_time() - t0 < window_ms:
        msg = radio.receive()
        if msg is None:
            sleep(5)
            continue
        p = str(msg).strip().split(",")
        if len(p) < 3:
            continue
        try:
            if p[0] == "R" and len(p) >= 5 and int(p[1]) == MY_ID:
                rx = float(p[2])
                ry = float(p[3])
                ra = float(p[4])
            elif p[0] == "T" and len(p) >= 4 and int(p[1]) == MY_ID:
                bx = float(p[2])
                by = float(p[3])
            elif p[0] == "B" and len(p) >= 3:
                bx = float(p[1])
                by = float(p[2])
        except ValueError:
            pass
    return rx, ry, ra, bx, by


def attendre_pose():
    rx = None
    while rx is None:
        rx, ry, ra, bx, by = lire_snapshot(400)
        if rx is None:
            display.show("R")
    return rx, ry, bx, by


# ==================== Programme (UNE SEULE FOIS) =====================
radio.config(group=GROUP, power=7)
radio.on()
stop()
enc = lire_encodeurs()
if enc is not None:
    gp, dp = enc
display.show(Image.HAPPY)

# 1) UN instantane : pose voiture + angle marqueur + balle
rx = bx = None
ra = 0.0
while rx is None or bx is None:
    rx, ry, ra, bx, by = lire_snapshot(400)
    if rx is None:
        display.show("R")
    elif bx is None:
        display.show("B")

# 2) plan : cap reel = angle marqueur + decalage ; angle a tourner + distance
dx = bx - rx
dy = by - ry
dist = math.sqrt(dx * dx + dy * dy)
cap = math.radians(ANGLE_SIGN * ra + ANGLE_OFFSET_DEG)
rel = wrap(math.atan2(dy, dx) - cap)
rel_deg = rel * 180.0 / math.pi

# 3) affiche le plan : A<deg> D<cm>
# display.scroll("A" + str(int(rel_deg)) + " D" + str(int(dist * 100)))

# 4) tourner puis avancer vers la balle
aller_a(SENS_TURN * rel, dist)

# 5) fini
stop()
while True:
    display.show(Image.YES)
    sleep(1000)
