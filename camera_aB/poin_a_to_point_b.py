# groupe 1 Lucas et Hugo
from microbit import *
from math import cos, pi, sqrt, atan2,sin

ADDR = 0x10

TICKS_PAR_TOUR_ROUE = 78
TOURS_PAR_METRE = 7.4
TICKS_PAR_METRE = TICKS_PAR_TOUR_ROUE * TOURS_PAR_METRE
ECART_ROUES_TICKS = 50

TRAJECTOIRE = [
    (-1, -1, 0),
    (1, -1, 90)
]


VITESSE_MIN = 40
VITESSE_MAX = 255
VITESSE_MAX_RECUL_CORRECTION = VITESSE_MAX

KP_DISTANCE = 0.008
KI_DISTANCE = 0.01
KD_DISTANCE = 0.1
KP_DROIT = 0.02

TEMPS_INERTIE_MS = 180

TOLERANCE_DISTANCE_TICKS = int(0.05 * TICKS_PAR_TOUR_ROUE)
TOLERANCE_POSITION_TICKS = int(0.10 * TICKS_PAR_TOUR_ROUE)

VITESSE_MIN_ROTATION = 30
VITESSE_MAX_ROTATION = 100

KP_ANGLE = 45
KI_ANGLE = 10
KD_ANGLE = 35

INTEGRALE_ANGLE_MAX = 1.5
TOLERANCE_ANGLE_DEGRES = 4
TOLERANCE_ANGLE_RAD = TOLERANCE_ANGLE_DEGRES * pi / 180
NB_BOUCLES_STABLES_ANGLE = 5

HOLD_REPRISE_ANGLE_DEGRES = 15
HOLD_REPRISE_ANGLE_RAD = HOLD_REPRISE_ANGLE_DEGRES * pi / 180
HOLD_REPRISE_POSITION_TICKS = int(0.25 * TICKS_PAR_TOUR_ROUE)
HOLD_PAUSE_APRES_CORRECTION_MS = 800

LOOP_MS = 50

DIR_STOP = 0
DIR_AVANT = 1
DIR_ARRIERE = 2

DEBUG = False

ancien_gauche = 0
ancien_droite = 0

x_ticks = 0
y_ticks = 0
theta = 0

signe_commande_gauche = 0
signe_commande_droite = 0

integrale_angle = 0
erreur_angle_precedente = 0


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


def deg_to_rad(deg):
    return deg * pi / 180


def rad_to_deg(rad):
    return rad * 180 / pi


def tours_to_ticks(tours):
    return tours * TICKS_PAR_TOUR_ROUE


def ticks_to_tours(ticks):
    return ticks / TICKS_PAR_TOUR_ROUE


def metres_to_tours(metres):
    return metres * TOURS_PAR_METRE


def tours_to_metres(tours):
    return tours / TOURS_PAR_METRE


def metres_to_ticks(metres):
    return metres * TICKS_PAR_METRE


def ticks_to_metres(ticks):
    return ticks / TICKS_PAR_METRE


def distance_metres(xa, ya, xb, yb):
    dx = xb - xa
    dy = yb - ya
    return sqrt(dx * dx + dy * dy)


def i2c_write_safe(data):
    try:
        i2c.write(ADDR, bytearray(data))
        return True
    except OSError:
        sleep(100)
        return False


def i2c_read_safe(reg, nb_octets):
    try:
        i2c.write(ADDR, bytearray([reg]))
        data = i2c.read(ADDR, nb_octets)
        return data
    except OSError:
        sleep(100)
        return None


def write_motor(reg, direction, speed):
    speed = int(clamp(speed, 0, 255))
    i2c_write_safe([reg, direction, speed])


def moteur_gauche(direction, speed):
    write_motor(0x00, direction, speed)


def moteur_droit(direction, speed):
    write_motor(0x02, direction, speed)


def stop():
    global signe_commande_gauche, signe_commande_droite
    moteur_gauche(DIR_STOP, 0)
    moteur_droit(DIR_STOP, 0)
    signe_commande_gauche = 0
    signe_commande_droite = 0


def commander_moteur_gauche_signe(vitesse):
    vitesse = int(vitesse)
    if vitesse > 0:
        moteur_gauche(DIR_AVANT, vitesse)
    elif vitesse < 0:
        moteur_gauche(DIR_ARRIERE, abs(vitesse))
    else:
        moteur_gauche(DIR_STOP, 0)


def commander_moteur_droit_signe(vitesse):
    vitesse = int(vitesse)
    if vitesse > 0:
        moteur_droit(DIR_AVANT, vitesse)
    elif vitesse < 0:
        moteur_droit(DIR_ARRIERE, abs(vitesse))
    else:
        moteur_droit(DIR_STOP, 0)


def clamp_vitesse_signee(v, vmin, vmax):
    if v > 0:
        return clamp(v, vmin, vmax)
    if v < 0:
        return -clamp(abs(v), vmin, vmax)
    return 0


def commander_roues_signees(vg, vd, vmin, vmax):
    global signe_commande_gauche, signe_commande_droite

    vg = int(clamp_vitesse_signee(vg, vmin, vmax))
    vd = int(clamp_vitesse_signee(vd, vmin, vmax))

    if vg > 0:
        signe_commande_gauche = 1
    elif vg < 0:
        signe_commande_gauche = -1
    else:
        signe_commande_gauche = 0

    if vd > 0:
        signe_commande_droite = 1
    elif vd < 0:
        signe_commande_droite = -1
    else:
        signe_commande_droite = 0

    commander_moteur_gauche_signe(vg)
    commander_moteur_droit_signe(vd)


def avancer(vg, vd):
    commander_roues_signees(vg, vd, VITESSE_MIN, VITESSE_MAX)


def reculer(vg, vd):
    commander_roues_signees(-vg, -vd, VITESSE_MIN, VITESSE_MAX_RECUL_CORRECTION)


def lire_etat_moteurs():
    data = i2c_read_safe(0x00, 4)
    if data is None or len(data) != 4:
        return None

    dir_gauche = data[0]
    vitesse_gauche = data[1]
    dir_droite = data[2]
    vitesse_droite = data[3]

    return dir_gauche, vitesse_gauche, dir_droite, vitesse_droite


def direction_vers_signe(direction):
    if direction == DIR_AVANT:
        return 1
    if direction == DIR_ARRIERE:
        return -1
    return 0


def read_encoders():
    data = i2c_read_safe(0x04, 4)
    if data is None:
        return None

    gauche = data[0] * 256 + data[1]
    droite = data[2] * 256 + data[3]
    return gauche, droite


def reset_encoders():
    i2c_write_safe([0x04, 0x00, 0x00, 0x00, 0x00])


def delta_u16(nouveau, ancien):
    delta = nouveau - ancien
    if delta > 32767:
        delta -= 65536
    elif delta < -32768:
        delta += 65536
    return delta


def attendre_lecture_encodeur():
    enc = read_encoders()
    while enc is None:
        stop()
        sleep(300)
        enc = read_encoders()
    return enc


def maj_odometrie(delta_gauche, delta_droite):
    global x_ticks, y_ticks, theta

    delta_distance = (delta_gauche + delta_droite) / 2
    delta_theta = (delta_droite - delta_gauche) / ECART_ROUES_TICKS

    theta_milieu = theta + delta_theta / 2

    x_ticks += delta_distance * cos(theta_milieu)
    y_ticks += delta_distance * sin(theta_milieu)
    theta = normaliser_angle(theta + delta_theta)

    return delta_distance, delta_theta


def lire_delta_odometrie():
    global ancien_gauche, ancien_droite

    enc = read_encoders()
    if enc is None:
        return None

    nouveau_gauche, nouveau_droite = enc

    dg_raw = delta_u16(nouveau_gauche, ancien_gauche)
    dd_raw = delta_u16(nouveau_droite, ancien_droite)

    ancien_gauche = nouveau_gauche
    ancien_droite = nouveau_droite

    etat_moteurs = lire_etat_moteurs()
    if etat_moteurs is not None:
        dir_gauche, vitesse_gauche, dir_droite, vitesse_droite = etat_moteurs
        signe_gauche = direction_vers_signe(dir_gauche)
        signe_droite = direction_vers_signe(dir_droite)
    else:
        signe_gauche = 0
        signe_droite = 0

    if signe_gauche == 0:
        signe_gauche = signe_commande_gauche
    if signe_droite == 0:
        signe_droite = signe_commande_droite

    delta_gauche = signe_gauche * abs(dg_raw)
    delta_droite = signe_droite * abs(dd_raw)

    delta_distance, delta_theta = maj_odometrie(delta_gauche, delta_droite)

    return dg_raw, dd_raw, delta_gauche, delta_droite, delta_distance, delta_theta


def initialiser_robot(x_depart_metres, y_depart_metres, angle_depart_degres):
    global ancien_gauche, ancien_droite
    global x_ticks, y_ticks, theta
    global integrale_angle, erreur_angle_precedente

    stop()
    sleep(300)

    reset_encoders()
    sleep(300)
    ancien_gauche, ancien_droite = attendre_lecture_encodeur()

    x_ticks = metres_to_ticks(x_depart_metres)
    y_ticks = metres_to_ticks(y_depart_metres)
    theta = deg_to_rad(angle_depart_degres)

    integrale_angle = 0
    erreur_angle_precedente = 0


def recaler_odometrie(x_metres, y_metres, angle_degres):
    global x_ticks, y_ticks, theta
    x_ticks = metres_to_ticks(x_metres)
    y_ticks = metres_to_ticks(y_metres)
    theta = deg_to_rad(angle_degres)


def reset_pid_angle(theta_cible):
    global integrale_angle, erreur_angle_precedente
    integrale_angle = 0
    erreur_angle_precedente = normaliser_angle(theta_cible - theta)


def calcul_rotation_pid(erreur_angle):
    global integrale_angle, erreur_angle_precedente

    integrale_angle += erreur_angle
    integrale_angle = clamp(integrale_angle, -INTEGRALE_ANGLE_MAX, INTEGRALE_ANGLE_MAX)

    derivee_angle = erreur_angle - erreur_angle_precedente
    erreur_angle_precedente = erreur_angle

    commande = KP_ANGLE * erreur_angle + KI_ANGLE * integrale_angle + KD_ANGLE * derivee_angle

    vitesse = abs(commande)
    vitesse = clamp(vitesse, VITESSE_MIN_ROTATION, VITESSE_MAX_ROTATION)

    if commande > 0:
        vg = -vitesse
        vd = vitesse
    else:
        vg = vitesse
        vd = -vitesse

    return vg, vd


def turn(angle_degres):
    theta_cible = deg_to_rad(angle_degres)
    reset_pid_angle(theta_cible)
    compteur_stable = 0

    while True:
        infos = lire_delta_odometrie()
        if infos is None:
            stop()
            reset_pid_angle(theta_cible)
            compteur_stable = 0
            sleep(LOOP_MS)
            continue

        dg_raw, dd_raw, delta_gauche, delta_droite, delta_distance, delta_theta = infos

        erreur_angle = normaliser_angle(theta_cible - theta)

        vitesse_angle = abs(delta_theta)
        inertie_angle = vitesse_angle * (TEMPS_INERTIE_MS / LOOP_MS)

        if erreur_angle > 0:
            erreur_corrigee = erreur_angle - inertie_angle
        else:
            erreur_corrigee = erreur_angle + inertie_angle

        if DEBUG:
            print("TURN theta:", rad_to_deg(theta), "cible:", angle_degres, "err:", rad_to_deg(erreur_angle))

        if abs(erreur_angle) <= TOLERANCE_ANGLE_RAD:
            stop()
            compteur_stable += 1

            if compteur_stable >= NB_BOUCLES_STABLES_ANGLE:
                reset_pid_angle(theta_cible)
                sleep(LOOP_MS)
                return

            sleep(LOOP_MS)
            continue

        compteur_stable = 0
        vg, vd = calcul_rotation_pid(erreur_corrigee)
        commander_roues_signees(vg, vd, VITESSE_MIN_ROTATION, VITESSE_MAX_ROTATION)

        sleep(LOOP_MS)


def move(distance_metres_consigne):
    objectif_ticks = metres_to_ticks(distance_metres_consigne)

    position_gauche_locale = 0
    position_droite_locale = 0
    distance_parcourue = 0

    erreur_precedente = objectif_ticks
    integrale = 0

    while True:
        infos = lire_delta_odometrie()
        if infos is None:
            stop()
            sleep(LOOP_MS)
            continue

        dg_raw, dd_raw, delta_gauche, delta_droite, delta_distance, delta_theta = infos

        position_gauche_locale += delta_gauche
        position_droite_locale += delta_droite
        distance_parcourue += delta_distance

        erreur = objectif_ticks - distance_parcourue

        vitesse_ticks = (abs(delta_gauche) + abs(delta_droite)) / 2
        inertie_ticks = vitesse_ticks * (TEMPS_INERTIE_MS / LOOP_MS)

        if erreur > 0:
            erreur_corrigee = erreur - inertie_ticks
        else:
            erreur_corrigee = erreur + inertie_ticks

        if DEBUG:
            print("MOVE dist:", ticks_to_metres(distance_parcourue), "objectif:", distance_metres_consigne, "err_ticks:", erreur)

        if abs(erreur) <= TOLERANCE_DISTANCE_TICKS:
            stop()
            sleep(LOOP_MS)
            return

        integrale += erreur_corrigee
        integrale = clamp(integrale, -3000, 3000)

        derivee = erreur_corrigee - erreur_precedente
        erreur_precedente = erreur_corrigee

        commande = KP_DISTANCE * erreur_corrigee + KI_DISTANCE * integrale + KD_DISTANCE * derivee

        vitesse_base = abs(commande)
        vitesse_base = clamp(vitesse_base, VITESSE_MIN, VITESSE_MAX)

        erreur_droit = position_gauche_locale - position_droite_locale
        correction = KP_DROIT * erreur_droit

        if erreur > 0:
            vg = vitesse_base - correction
            vd = vitesse_base + correction
            vg = clamp(vg, VITESSE_MIN, VITESSE_MAX)
            vd = clamp(vd, VITESSE_MIN, VITESSE_MAX)
            avancer(vg, vd)
        else:
            vg = vitesse_base + correction
            vd = vitesse_base - correction
            vg = clamp(vg, VITESSE_MIN, VITESSE_MAX_RECUL_CORRECTION)
            vd = clamp(vd, VITESSE_MIN, VITESSE_MAX_RECUL_CORRECTION)
            reculer(vg, vd)

        sleep(LOOP_MS)


def distance_vers_cible_ticks(x_cible_ticks, y_cible_ticks):
    dx = x_cible_ticks - x_ticks
    dy = y_cible_ticks - y_ticks
    return dx, dy, sqrt(dx * dx + dy * dy)


def goto_pose_geometrique(x_cible_metres, y_cible_metres, angle_final_degres):
    x_cible_ticks = metres_to_ticks(x_cible_metres)
    y_cible_ticks = metres_to_ticks(y_cible_metres)

    dx, dy, distance_ticks = distance_vers_cible_ticks(x_cible_ticks, y_cible_ticks)

    if distance_ticks > TOLERANCE_POSITION_TICKS:
        angle_vers_cible = rad_to_deg(atan2(dy, dx))
        distance_a_parcourir = ticks_to_metres(distance_ticks)
        turn(angle_vers_cible)
        move(distance_a_parcourir)

    turn(angle_final_degres)
    recaler_odometrie(x_cible_metres, y_cible_metres, angle_final_degres)
    stop()


def goto_pose(x_cible_metres, y_cible_metres, angle_cible_degres):
    goto_pose_geometrique(x_cible_metres, y_cible_metres, angle_cible_degres)


def hold_position(x_cible_metres, y_cible_metres, angle_cible_degres):
    x_cible_ticks = metres_to_ticks(x_cible_metres)
    y_cible_ticks = metres_to_ticks(y_cible_metres)
    theta_cible = deg_to_rad(angle_cible_degres)

    prochaine_correction_ms = running_time() + HOLD_PAUSE_APRES_CORRECTION_MS

    while True:
        infos = lire_delta_odometrie()
        if infos is None:
            stop()
            sleep(LOOP_MS)
            continue

        dx, dy, distance_ticks = distance_vers_cible_ticks(x_cible_ticks, y_cible_ticks)
        erreur_angle = normaliser_angle(theta_cible - theta)

        if DEBUG:
            print("HOLD x:", ticks_to_metres(x_ticks), "y:", ticks_to_metres(y_ticks), "theta:", rad_to_deg(theta), "dist_err:", ticks_to_metres(distance_ticks), "angle_err:", rad_to_deg(erreur_angle))

        if distance_ticks <= HOLD_REPRISE_POSITION_TICKS and abs(erreur_angle) <= HOLD_REPRISE_ANGLE_RAD:
            stop()
            sleep(LOOP_MS)
            continue

        if running_time() < prochaine_correction_ms:
            stop()
            sleep(LOOP_MS)
            continue

        if distance_ticks > HOLD_REPRISE_POSITION_TICKS:
            goto_pose(x_cible_metres, y_cible_metres, angle_cible_degres)
            prochaine_correction_ms = running_time() + HOLD_PAUSE_APRES_CORRECTION_MS
        elif abs(erreur_angle) > HOLD_REPRISE_ANGLE_RAD:
            turn(angle_cible_degres)
            recaler_odometrie(x_cible_metres, y_cible_metres, angle_cible_degres)
            prochaine_correction_ms = running_time() + HOLD_PAUSE_APRES_CORRECTION_MS
        else:
            stop()
            sleep(LOOP_MS)


def executer_trajectoire(points):
    for x_cible, y_cible, angle_cible in points:
        goto_pose(x_cible, y_cible, angle_cible)
        sleep(500)


sleep(1000)
initialiser_robot(0, 0, 0)
executer_trajectoire(TRAJECTOIRE)
xf, yf, af = TRAJECTOIRE[-1]
hold_position(xf, yf, af)