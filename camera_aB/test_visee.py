# groupe 1 Lucas et Hugo
# AUTO-CALIBRATION DE LA ROTATION
#
# Le robot commande un virage CONNU en odometrie (+90 deg puis -90 deg) et
# MESURE la vraie rotation grace a l'angle de la camera (champ angle du
# message R). Il en deduit le bon L (largeur de voie) et le bon SENS_TURN.
#
# Pose le robot bien visible par la camera, immobile, et lance.
# Il fait defiler :   d1  d2  L<xxx>  S<+/->
#   d1 = rotation reelle mesuree pour un ordre de +90 deg (deg camera)
#   d2 = rotation reelle mesuree pour un ordre de -90 deg
#   L<xxx>  = valeur de L a mettre dans chasse_balle.py (en mm : 87 -> L=0.087)
#   S<+/->  = SENS_TURN a mettre (+ -> 1 ; - -> -1)
#
# Refais-le 2-3 fois : si d1,d2 sont stables -> applique L et S affiches.
# uflash microbit/test_visee.py
from microbit import *
import radio
import math

GROUP = 42
MY_ID = 4

ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02
ENCODERS = 0x04
FORWARD, BACKWARD = 1, 2

R = 0.0215
M_PAR_IMP = (2 * math.pi * R) / 78.0
L = 0.085                          # valeur ACTUELLE (point de depart de la calib)

V_MAX = 200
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
SNAP_MS = 400
SEG_TIMEOUT_MS = 5000
TEST_DEG = 90                      # amplitude du virage de test

angle = 0.0
gp = dp = 0
cible_angle = 0.0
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


def wrap_deg(a):
    return ((a + 180.0) % 360.0) - 180.0


def update_angle():
    global gp, dp, angle
    enc = lire_encodeurs()
    if enc is None:
        return
    g, d = enc
    dg = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    dd = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d
    dist_g = dg * M_PAR_IMP
    dist_d = dd * M_PAR_IMP
    angle += (dist_d - dist_g) / L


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


def tourner_odo(deg):
    # tourne de 'deg' en ODOMETRIE (repere local remis a 0)
    global angle, cible_angle, ea_prev, integ_a, cmdw_prev, derivA_filt, gp, dp
    angle = 0.0
    cible_angle = math.radians(deg)
    ea_prev = wrap(cible_angle)
    integ_a = 0.0
    cmdw_prev = 0.0
    derivA_filt = 0.0
    enc = lire_encodeurs()
    if enc is not None:
        gp, dp = enc
    settle = 0
    t_prev = running_time()
    t_start = t_prev
    while True:
        t = running_time()
        dt = (t - t_prev) / 1000.0
        t_prev = t
        if dt <= 0:
            dt = 0.001
        update_angle()
        cmd_w, err_a = pid_rotation(dt)
        move(0, cmd_w)
        if abs(err_a) < TOL_ANGLE:
            settle += 1
            if settle >= SETTLE_N:
                break
        else:
            settle = 0
        if running_time() - t_start > SEG_TIMEOUT_MS:
            break
        sleep(10)
    stop()


def lire_angle_camera(window_ms):
    # renvoie le DERNIER angle (deg) recu pour notre voiture, ou None
    ra = None
    t0 = running_time()
    while running_time() - t0 < window_ms:
        msg = radio.receive()
        if msg is None:
            sleep(5)
            continue
        p = str(msg).strip().split(",")
        if len(p) >= 5 and p[0] == "R":
            try:
                if int(p[1]) == MY_ID:
                    ra = float(p[4])
            except ValueError:
                pass
    return ra


radio.config(group=GROUP, power=7)
radio.on()
stop()
enc = lire_encodeurs()
if enc is not None:
    gp, dp = enc
display.show(Image.HAPPY)

while True:
    a0 = lire_angle_camera(SNAP_MS)
    if a0 is None:
        display.show("R")
        continue

    tourner_odo(TEST_DEG)               # ordre +90 deg (odometrie)
    sleep(300)
    a1 = lire_angle_camera(SNAP_MS)

    tourner_odo(-TEST_DEG)              # ordre -90 deg (retour)
    sleep(300)
    a2 = lire_angle_camera(SNAP_MS)

    if a1 is None or a2 is None:
        display.show("R")
        continue

    d1 = wrap_deg(a1 - a0)             # rotation reelle pour +90
    d2 = wrap_deg(a2 - a1)             # rotation reelle pour -90

    # gain signe : Delta_angle_camera par degre commande
    g = (d1 - d2) / (2.0 * TEST_DEG)
    if abs(g) < 0.05:
        display.scroll("g~0?")
        continue

    L_new = L / abs(g)
    sens = "1" if g > 0 else "-"
    display.scroll(str(int(d1)) + " " + str(int(d2)) + " L" + str(int(L_new * 1000)) + " S" + sens)
    sleep(2000)
