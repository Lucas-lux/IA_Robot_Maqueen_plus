# groupe 1 Lucas et Hugo
# Voiture : reçoit R,x,y,angle et T,x,y via radio (hub GROUP=42)
# uflash microbit/goto_ball.py
from microbit import *
from math import cos, pi, sqrt, atan2, sin
import radio

ADDR = 0x10
GROUP = 42

TICKS_PAR_TOUR_ROUE = 78
TOURS_PAR_METRE = 7.4
TICKS_PAR_METRE = TICKS_PAR_TOUR_ROUE * TOURS_PAR_METRE
ECART_ROUES_TICKS = 50

VITESSE_MIN = 40
VITESSE_MAX = 180
VITESSE_MAX_ROT = 90

KP_ANGLE = 70
KP_DIST = 120
STOP_DIST_M = 0.06
ANGLE_STOP = 0.35

DIR_STOP = 0
DIR_AVANT = 1
DIR_ARRIERE = 2

x_ticks = 0
y_ticks = 0
theta = 0
ancien_gauche = 0
ancien_droite = 0
signe_gauche = 0
signe_droite = 0

target_x_m = None
target_y_m = None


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
    vg = int(clamp(vg, -VITESSE_MAX, VITESSE_MAX))
    vd = int(clamp(vd, -VITESSE_MAX, VITESSE_MAX))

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
    global target_x_m, target_y_m
    parts = str(msg).strip().split(",")
    if len(parts) < 2:
        return
    if parts[0] == "R" and len(parts) >= 4:
        recaler(float(parts[1]), float(parts[2]), float(parts[3]))
        display.show(Image.ARROW_N)
    elif parts[0] == "T" and len(parts) >= 3:
        target_x_m = float(parts[1])
        target_y_m = float(parts[2])
        display.show(Image.TRIANGLE)


def suivre_cible():
    if target_x_m is None or target_y_m is None:
        return

    lire_odometrie()

    dx = target_x_m - ticks_to_metres(x_ticks)
    dy = target_y_m - ticks_to_metres(y_ticks)
    dist = sqrt(dx * dx + dy * dy)

    if dist < STOP_DIST_M:
        stop()
        display.show(Image.YES)
        return

    angle_cible = atan2(dy, dx)
    err = normaliser_angle(angle_cible - theta)

    v_rot = clamp(err * KP_ANGLE, -VITESSE_MAX_ROT, VITESSE_MAX_ROT)
    v_fwd = 0
    if abs(err) < ANGLE_STOP:
        v_fwd = clamp(dist * KP_DIST, VITESSE_MIN, VITESSE_MAX)

    commander(v_fwd - v_rot, v_fwd + v_rot)


radio.config(group=GROUP, power=7)
radio.on()
sleep(1000)
init_robot()
display.show(Image.HAPPY)

while True:
    msg = radio.receive()
    if msg is not None:
        traiter_radio(msg)
    suivre_cible()
    sleep(50)
