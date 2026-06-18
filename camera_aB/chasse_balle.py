# groupe 1 Lucas et Hugo
# Chasse la balle en SEQUENTIEL (technique A_to_B : tourner puis avancer).
#
# Principe demande :
#   1) on lit UN instantane de la radio (pose voiture R + balle B) ;
#   2) on calcule l'angle RELATIF a tourner et la distance a parcourir ;
#   3) on execute aller_a() : on tourne sur place puis on avance (bloquant),
#      dans le repere LOCAL du robot (depart = origine) -> robuste ;
#   4) on RELIT la radio et on recommence. Pres de la balle -> on TAPE.
#
# Messages radio (hub GROUP=42) :
#   R,<id>,x,y,angle   -> pose voiture (m, deg)
#   B,x,y              -> balle (m)        [T,<id>,x,y accepte aussi]
#
# uflash microbit/chasse_balle.py
from microbit import *
import radio
import math

# -------------------- Reseau / identite -------------------------------
GROUP = 42
MY_ID = 4                          # ID ArUco de CETTE voiture

# ---- LE SEUL reglage delicat : sens de virage ------------------------
# Si la voiture tourne du MAUVAIS cote (s'eloigne de la balle), mets -1.
SENS_TURN = 1
# Decalage (deg) marqueur ArUco -> axe d'avance reel (si "se croit aligne"
# mais pointe a cote). Laisse 0 au depart.
ANGLE_OFFSET_DEG = 0.0

# -------------------- Registres / materiel ----------------------------
ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
SPD_LEFT, SPD_RIGHT = 0x00, 0x02
ENCODERS = 0x04
FORWARD, BACKWARD = 1, 2

# -------------------- Geometrie (odometrie) ---------------------------
R = 0.0215
M_PAR_IMP = (2 * math.pi * R) / 78.0
L = 0.085

V_MAX = 200

# -------------------- PID AVANCE -> cmd_v  (= A_to_B) ------------------
KP_D = 1100.0
KI_D = 2000.0
KD_D = 180.0
ID_MAX = 0.06
ID_ZONE = 0.05
VMIN_D = 45
VCMD_D_MAX = 200
ZM_DIST = 0.010
REVEIL_DIST = 0.015

# -------------------- PID ROTATION -> cmd_w (= A_to_B) ----------------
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

# -------------------- Sequencement / frappe ---------------------------
SNAP_MS = 300                      # fenetre d'ecoute radio pour un instantane
SEG_TIMEOUT_MS = 4000              # securite : un segment ne dure jamais +
STEP_MAX = 0.50                    # avance max par segment (puis on relit)
APPROCHE_MARGE = 0.06              # on s'arrete 6 cm avant la coord de la balle
KICK_TRIGGER = 0.18                # sous 18 cm -> on vise et on TAPE
V_KICK = V_MAX                     # vitesse de frappe
KICK_MS = 400                      # duree de la frappe

TOURNE, AVANCE, FINI = 0, 1, 2

# -------------------- Etat (repere LOCAL, remis a 0 par segment) -------
x = 0.0
y = 0.0
angle = 0.0
distance = 0.0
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


# ==================== Couche materielle (I2C protege) ================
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
    _set_roue(SPD_LEFT, cmd_v - cmd_w)
    _set_roue(SPD_RIGHT, cmd_v + cmd_w)


def stop():
    move(0, 0)


# ==================== Odometrie ======================================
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


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ==================== PID (= A_to_B) =================================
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


# ==================== Un segment : tourner puis avancer ==============
def aller_a(angle_rel, dist_m):
    # repere LOCAL : on repart de A = (0, 0, 0) et on vise (angle_rel, dist_m)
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
            display.show(Image.ARROW_E)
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
            display.show(Image.ARROW_N)
            if en_butee:
                etat = FINI

        if running_time() - t_start > SEG_TIMEOUT_MS:
            etat = FINI

        sleep(10)

    move(0, 0)


def frapper():
    display.show(Image.SKULL)
    t0 = running_time()
    while running_time() - t0 < KICK_MS:
        move(V_KICK, 0)
        sleep(10)
    move(0, 0)


# ==================== Instantane radio ===============================
def lire_snapshot(window_ms):
    # ecoute la radio pendant window_ms et garde le DERNIER R (mon id) + B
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


# ==================== Programme ======================================
radio.config(group=GROUP, power=7)
radio.on()
stop()
enc = lire_encodeurs()
if enc is not None:
    gp, dp = enc
display.show(Image.HAPPY)

while True:
    # 1) UN instantane radio (pose voiture + balle)
    rx, ry, ra, bx, by = lire_snapshot(SNAP_MS)

    if rx is None or bx is None:
        stop()
        display.show("R" if rx is None else "B")
        continue

    # 2) calcul de l'angle RELATIF et de la distance vers la balle
    dx = bx - rx
    dy = by - ry
    dist = math.sqrt(dx * dx + dy * dy)
    rel = wrap(math.atan2(dy, dx) - math.radians(ra - ANGLE_OFFSET_DEG))
    cible = SENS_TURN * rel

    # 3) execution
    if dist < KICK_TRIGGER:
        aller_a(cible, 0.0)        # on se met face a la balle
        frapper()                  # ... et on TAPE
    else:
        seg = dist - APPROCHE_MARGE
        if seg > STEP_MAX:
            seg = STEP_MAX
        if seg < 0.0:
            seg = 0.0
        aller_a(cible, seg)        # on tourne puis on avance d'un pas

    # 4) on RELIT la radio au prochain tour de boucle
