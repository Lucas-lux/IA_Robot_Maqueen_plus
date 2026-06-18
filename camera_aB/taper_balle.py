# groupe 1 Lucas et Hugo
# Voiture : recoit R,x,y,angle (sa pose) et T,x,y (la balle) via radio (hub GROUP=42)
# Elle FONCE vers la balle, la TAPE, puis RECOMMENCE en boucle tant qu'elle voit la balle.
# Base sur goto_ball.py (controle prouve) + etat de frappe + relance auto.
# uflash microbit/taper_balle.py
from microbit import *
from math import cos, pi, sqrt, atan2, sin
import radio

ADDR = 0x10
GROUP = 42

TICKS_PAR_TOUR_ROUE = 78
TOURS_PAR_METRE = 7.4
TICKS_PAR_METRE = TICKS_PAR_TOUR_ROUE * TOURS_PAR_METRE
ECART_ROUES_TICKS = 50

# -------------------- Vitesses ----------------------------------------
VITESSE_MIN = 40
VITESSE_MAX = 200                  # vitesse de charge vers la balle
VITESSE_MAX_ROT = 90               # vitesse de rotation (visee)

# -------------------- Gains de pilotage -------------------------------
KP_ANGLE = 70                      # rotation proportionnelle au cap
KP_DIST = 200                      # avance proportionnelle a la distance (charge)
ANGLE_STOP = 0.35                  # rad (~20 deg) : on avance seulement si on vise

# -------------------- Frappe ------------------------------------------
KICK_DIST_M = 0.12                 # a 12 cm + bien vise -> on declenche la frappe
KICK_SPEED = 255                   # plein gaz pour taper
KICK_MS = 350                      # duree de l'impulsion de frappe

# -------------------- Detection de la balle ---------------------------
BALL_TIMEOUT_MS = 1500             # sans nouvelle position depuis 1.5 s -> balle perdue

LOOP_MS = 50

DIR_STOP = 0
DIR_AVANT = 1
DIR_ARRIERE = 2

# -------------------- Etats -------------------------------------------
SEEK, KICK = 0, 1

x_ticks = 0
y_ticks = 0
theta = 0
ancien_gauche = 0
ancien_droite = 0
signe_gauche = 0
signe_droite = 0

target_x_m = None
target_y_m = None
dernier_target_ms = 0


def clamp(v, mini, maxi):
    if v < mini:
        return mini
    if v > maxi:
        return maxi
    return v


def normaliser_angle(a):
    while a > pi:
        a -= 2 * pi
    while a < -pi:
        a += 2 * pi
    return a


def deg_to_rad(d):
    return d * pi / 180


def metres_to_ticks(m):
    return m * TICKS_PAR_METRE


def ticks_to_metres(t):
    return t / TICKS_PAR_METRE


def i2c_write(data):
    try:
        i2c.write(ADDR, bytearray(data))
        return True
    except OSError:
        sleep(50)
        return False


def i2c_read(reg, n):
    try:
        i2c.write(ADDR, bytearray([reg]))
        return i2c.read(ADDR, n)
    except OSError:
        sleep(50)
        return None


def stop():
    global signe_gauche, signe_droite
    i2c_write([0x00, DIR_STOP, 0, DIR_STOP, 0])
    signe_gauche = 0
    signe_droite = 0


def commander(vg, vd):
    global signe_gauche, signe_droite
    vg = int(clamp(vg, -KICK_SPEED, KICK_SPEED))
    vd = int(clamp(vd, -KICK_SPEED, KICK_SPEED))

    if vg > 0:
        i2c_write([0x00, DIR_AVANT, vg])
        signe_gauche = 1
    elif vg < 0:
        i2c_write([0x00, DIR_ARRIERE, -vg])
        signe_gauche = -1
    else:
        i2c_write([0x00, DIR_STOP, 0])
        signe_gauche = 0

    if vd > 0:
        i2c_write([0x02, DIR_AVANT, vd])
        signe_droite = 1
    elif vd < 0:
        i2c_write([0x02, DIR_ARRIERE, -vd])
        signe_droite = -1
    else:
        i2c_write([0x02, DIR_STOP, 0])
        signe_droite = 0


def delta_u16(nouveau, ancien):
    d = nouveau - ancien
    if d > 32767:
        d -= 65536
    elif d < -32768:
        d += 65536
    return d


def maj_odometrie(dg, dd):
    global x_ticks, y_ticks, theta
    dd_dist = (dg + dd) / 2
    d_theta = (dd - dg) / ECART_ROUES_TICKS
    th_mid = theta + d_theta / 2
    x_ticks += dd_dist * cos(th_mid)
    y_ticks += dd_dist * sin(th_mid)
    theta = normaliser_angle(theta + d_theta)


def lire_odometrie():
    global ancien_gauche, ancien_droite, signe_gauche, signe_droite
    data = i2c_read(0x04, 4)
    if data is None:
        return

    g = data[0] * 256 + data[1]
    d = data[2] * 256 + data[3]
    dg = delta_u16(g, ancien_gauche)
    dd = delta_u16(d, ancien_droite)
    ancien_gauche = g
    ancien_droite = d

    etat = i2c_read(0x00, 4)
    if etat is not None:
        sg = 1 if etat[0] == DIR_AVANT else (-1 if etat[0] == DIR_ARRIERE else signe_gauche)
        sd = 1 if etat[2] == DIR_AVANT else (-1 if etat[2] == DIR_ARRIERE else signe_droite)
    else:
        sg = signe_gauche
        sd = signe_droite

    maj_odometrie(sg * abs(dg), sd * abs(dd))


def recaler(x_m, y_m, angle_deg):
    global x_ticks, y_ticks, theta
    x_ticks = metres_to_ticks(x_m)
    y_ticks = metres_to_ticks(y_m)
    theta = deg_to_rad(angle_deg)


def init_robot():
    global ancien_gauche, ancien_droite
    stop()
    sleep(300)
    i2c_write([0x04, 0x00, 0x00, 0x00, 0x00])
    sleep(300)
    data = i2c_read(0x04, 4)
    if data is not None:
        ancien_gauche = data[0] * 256 + data[1]
        ancien_droite = data[2] * 256 + data[3]
    recaler(0, 0, 0)


def traiter_radio(msg):
    global target_x_m, target_y_m, dernier_target_ms
    parts = str(msg).strip().split(",")
    if len(parts) < 2:
        return
    if parts[0] == "R" and len(parts) >= 4:
        # recalage de NOTRE pose vue par la camera
        recaler(float(parts[1]), float(parts[2]), float(parts[3]))
    elif parts[0] == "T" and len(parts) >= 3:
        # position de la BALLE + horodatage (sert a savoir si on la voit encore)
        target_x_m = float(parts[1])
        target_y_m = float(parts[2])
        dernier_target_ms = running_time()
    # "B,bx,by" (pixels) : ignore


def balle_visible():
    if target_x_m is None:
        return False
    return (running_time() - dernier_target_ms) <= BALL_TIMEOUT_MS


# ==================== Programme =======================================
radio.config(group=GROUP, power=7)
radio.on()
sleep(1000)
init_robot()
display.show(Image.HAPPY)

etat = SEEK
kick_start = 0

while True:
    # 1) on vide la file radio (garde la derniere pose + balle)
    msg = radio.receive()
    while msg is not None:
        traiter_radio(msg)
        msg = radio.receive()

    # 2) odometrie
    lire_odometrie()

    # 3) balle perdue ? -> on attend a l'arret
    if not balle_visible():
        stop()
        display.show(Image.ASLEEP)
        etat = SEEK
        sleep(LOOP_MS)
        continue

    # 4) erreurs vers la balle
    dx = target_x_m - ticks_to_metres(x_ticks)
    dy = target_y_m - ticks_to_metres(y_ticks)
    dist = sqrt(dx * dx + dy * dy)
    err = normaliser_angle(atan2(dy, dx) - theta)

    if etat == SEEK:
        # assez proche ET bien vise -> on TAPE
        if dist < KICK_DIST_M and abs(err) < ANGLE_STOP:
            etat = KICK
            kick_start = running_time()
            display.show(Image.SKULL)
        else:
            # on tourne pour viser, et on FONCE des qu'on est aligne
            v_rot = clamp(err * KP_ANGLE, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
            v_fwd = 0
            if abs(err) < ANGLE_STOP:
                v_fwd = clamp(dist * KP_DIST, VITESSE_MIN, VITESSE_MAX)
                display.show(Image.ARROW_N)
            else:
                display.show(Image.ARROW_E)
            commander(v_fwd - v_rot, v_fwd + v_rot)

    elif etat == KICK:
        # impulsion plein gaz tout droit : on traverse la balle
        commander(KICK_SPEED, KICK_SPEED)
        if running_time() - kick_start >= KICK_MS:
            stop()
            etat = SEEK            # on recommence : re-vise la balle (qui a bouge)

    sleep(LOOP_MS)
