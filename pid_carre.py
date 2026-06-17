from microbit import *
import math

# ======================================================================
#  TRAJECTOIRE CARRE - Maqueen Plus V2  (modele UNICYCLE, registre 0x10)
#
#  Le robot enchaine en boucle :  avance COTE  ->  tourne 90 deg  -> ...
#  ce qui dessine un carre, repete a l'infini.
#
#  Base sur pid_move.py (modele unicycle) :
#     move(v, w)     -> cinematique inverse (v, w -> vitesses des 2 roues)
#     update_pos(dt) -> cinematique directe (encodeurs -> v, w -> pose)
#  Deux PID tournent en parallele :
#     erreur de distance -> v   (avancer)
#     erreur de cap      -> w   (tourner / tenir le cap)
#
#  --- Machine a etats ---
#  ETAT "AVANCE" : on vise cible_dist (cap fige). Quand on y est et qu'on
#                  est arrete -> on passe a TOURNE.
#  ETAT "TOURNE" : on vise cible_angle += 90 deg (distance figee). Quand on
#                  y est et arrete -> cible_dist += COTE, retour a AVANCE.
#
#  Les cibles sont CUMULATIVES (on ajoute COTE / 90 deg a chaque cote),
#  donc l'odometrie n'est jamais remise a zero : pas de derive de comptage.
# ======================================================================

# -------------------- Registres / materiel ----------------------------
ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02   # sens : 0 arret / 1 avant / 2 recule
SPD_LEFT, SPD_RIGHT = 0x00, 0x02   # on ecrit [reg, sens, vitesse]
ENCODERS = 0x04                    # 4 octets : G=o0<<8|o1  D=o2<<8|o3 (magnitude)
FORWARD, BACKWARD = 1, 2

# -------------------- Geometrie du robot -------------------------------
R = 0.0215                         # rayon roue (m)
L = 0.10                           # ecartement des roues / VOIE (m) -- A CALIBRER !
IMP_PAR_TOUR = 78.0                # impulsions encodeur par tour de roue
RAD_PAR_IMP = (2 * math.pi) / IMP_PAR_TOUR   # radians de roue par impulsion

# -------------------- Forme du carre ----------------------------------
COTE = 0.10                        # longueur d'un cote (m) -> carre 10 x 10 cm
QUART = math.radians(90.0)         # angle d'un coin (rad)

# -------------------- Conversion vitesse roue -> commande PWM ---------
V_MAX = 200                        # commande PWM maxi
V_MIN = 28                         # plancher : sous ca la roue ne tourne pas
V_MAX_MS = 0.18                    # vitesse d'avance maxi (m/s) -> approche douce
                                   #   plus c'est petit, moins il depasse la cible
OMEGA_ROUE_MAX = V_MAX_MS / R      # vitesse de roue maxi (rad/s)
K_PWM = V_MAX / OMEGA_ROUE_MAX     # commande PWM par (rad/s de roue)

# -------------------- PID DISTANCE  (erreur metres -> v en m/s) -------
KP_V = 1.6
KI_V = 0.6
KD_V = 0.30
IV_MAX = 0.20
IV_ZONE = 0.05

# -------------------- PID CAP  (erreur rad -> w en rad/s) -------------
KP_W = 4.0
KI_W = 2.0
KD_W = 0.50
IW_MAX = 0.50
IW_ZONE = math.radians(8.0)
W_MAX = 3.0                        # vitesse de rotation maxi (rad/s)

# -------------------- Tolerances de "phase terminee" ------------------
TOL_DIST = 0.02                    # |err dist| < 2 cm   -> cote atteint
TOL_ANGLE = math.radians(4.0)      # |err cap|  < 4 deg  -> coin atteint
SETTLE_N = 2                       # nb de cycles dans la tolerance avant de
                                   #   valider la phase. PETIT exprès : on valide
                                   #   des l'arrivee, avant que l'elan ne fasse
                                   #   repasser l'erreur au-dessus du seuil (ce
                                   #   qui bloquait la transition -> pas de virage)

# -------------------- Etats de la machine -----------------------------
AVANCE, TOURNE = 0, 1

# -------------------- Etat global -------------------------------------
x = 0.0                            # position X (m)
y = 0.0                            # position Y (m)
angle = 0.0                        # orientation (rad)
distance = 0.0                     # distance signee parcourue (m)

cible_dist = COTE                  # premiere consigne : avancer un cote
cible_angle = 0.0                  # cap a tenir (rad)
etat = AVANCE
settle = 0                         # compteur d'anti-rebond

gp = dp = 0                        # encodeurs precedents
ev_prev = 0.0                      # erreur distance precedente (derivee)
ea_prev = 0.0                      # erreur cap precedente (derivee)
integ_v = 0.0                      # accumulateur integral distance
integ_w = 0.0                      # accumulateur integral cap


# ==================== Couche materielle ===============================
def lire(reg, n):
    i2c.write(ADDR, bytes([reg]))
    return i2c.read(ADDR, n)


def lire_encodeurs():
    d = lire(ENCODERS, 4)
    return (d[0] << 8 | d[1], d[2] << 8 | d[3])


def lire_sens(reg):
    return lire(reg, 1)[0]


def signe_roue(reg):
    s = lire_sens(reg)
    if s == FORWARD:
        return 1
    if s == BACKWARD:
        return -1
    return 0


def delta16(c, p):
    return ((c - p + 32768) % 65536) - 32768


def _set_roue(reg, cmd):
    # cmd signe -> une roue. >0 avant, <0 recule. Sature et applique V_MIN.
    if cmd > V_MAX:
        cmd = V_MAX
    elif cmd < -V_MAX:
        cmd = -V_MAX
    if 0 < cmd < V_MIN:
        cmd = V_MIN
    elif -V_MIN < cmd < 0:
        cmd = -V_MIN
    if cmd >= 0:
        sens, v = FORWARD, int(cmd)
    else:
        sens, v = BACKWARD, int(-cmd)
    i2c.write(ADDR, bytes([reg, sens, v]))


# ==================== CINEMATIQUE INVERSE : move(v, w) ================
def move(v, w):
    # v = vitesse d'avance (m/s), w = vitesse de rotation (rad/s)
    theta1 = v / R - (L / (2 * R)) * w   # roue GAUCHE
    theta2 = v / R + (L / (2 * R)) * w   # roue DROITE
    _set_roue(SPD_LEFT, K_PWM * theta1)
    _set_roue(SPD_RIGHT, K_PWM * theta2)


# ==================== CINEMATIQUE DIRECTE : odometrie ================
def update_pos(dt):
    global gp, dp, x, y, angle, distance
    g, d = lire_encodeurs()
    dig = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    did = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d

    theta1 = (dig * RAD_PAR_IMP) / dt    # vitesse roue GAUCHE (rad/s)
    theta2 = (did * RAD_PAR_IMP) / dt    # vitesse roue DROITE (rad/s)

    v = (R / 2.0) * (theta1 + theta2)
    w = (R / L) * (theta2 - theta1)

    x += v * math.cos(angle) * dt
    y += v * math.sin(angle) * dt
    angle += w * dt
    distance += v * dt


# ==================== Regulateurs PID ================================
def asservir(dt, etat):
    global ev_prev, ea_prev, integ_v, integ_w

    err_v = cible_dist - distance
    err_a = cible_angle - angle

    # ---- PID CAP : erreur (rad) -> w (rad/s) -- TOUJOURS actif ----
    # ZONE MORTE : dans la tolerance on commande 0 (pas de plancher V_MIN
    # qui ferait trembler). Sinon le robot ne s'immobilise jamais et la
    # machine a etats ne valide jamais la phase.
    if abs(err_a) < TOL_ANGLE:
        w = 0.0
        integ_w = 0.0
        ea_prev = err_a
    else:
        if abs(err_a) < IW_ZONE:
            integ_w += err_a * dt
            integ_w = max(-IW_MAX, min(IW_MAX, integ_w))
        else:
            integ_w = 0.0
        deriv_a = (err_a - ea_prev) / dt if dt > 0 else 0.0
        ea_prev = err_a
        w = KP_W * err_a + KI_W * integ_w + KD_W * deriv_a
        w = max(-W_MAX, min(W_MAX, w))

    # ---- PID DISTANCE : erreur (m) -> v (m/s) -- SEULEMENT en AVANCE ----
    # Pendant TOURNE on force v = 0 (pivot pur). En AVANCE, meme zone morte
    # que le cap : dans la tolerance on coupe, donc plus de tremblement.
    if etat == AVANCE and abs(err_v) >= TOL_DIST:
        if abs(err_v) < IV_ZONE:
            integ_v += err_v * dt
            integ_v = max(-IV_MAX, min(IV_MAX, integ_v))
        else:
            integ_v = 0.0
        deriv_v = (err_v - ev_prev) / dt if dt > 0 else 0.0
        ev_prev = err_v
        v = KP_V * err_v + KI_V * integ_v + KD_V * deriv_v
        v = max(-V_MAX_MS, min(V_MAX_MS, v))
    else:
        v = 0.0
        integ_v = 0.0
        ev_prev = err_v

    move(v, w)
    return err_v, err_a


# ==================== Machine a etats (le carre) =====================
def avancer_machine(err_v, err_a):
    # Fait progresser la sequence avance -> tourne -> avance ...
    global etat, cible_dist, cible_angle, settle

    if etat == AVANCE:
        display.show(Image.ARROW_N)
        # cote atteint : erreur de distance dans la tolerance, de facon stable
        if abs(err_v) < TOL_DIST:
            settle += 1
            if settle >= SETTLE_N:
                settle = 0
                cible_angle += QUART     # on demande le prochain coin (+90 deg)
                etat = TOURNE
        else:
            settle = 0

    else:  # etat == TOURNE
        display.show(Image.ARROW_E)
        # coin atteint : erreur de cap dans la tolerance, de facon stable
        if abs(err_a) < TOL_ANGLE:
            settle += 1
            if settle >= SETTLE_N:
                settle = 0
                cible_dist += COTE       # on demande le prochain cote
                etat = AVANCE
        else:
            settle = 0


# ==================== Programme =======================================
# Pose le robot, appuie sur A pour lancer (depart = coin du carre).
display.scroll("CARRE")
while not button_a.is_pressed():
    sleep(20)

gp, dp = lire_encodeurs()           # baseline encodeurs
x = y = angle = distance = 0.0
cible_dist = COTE
cible_angle = 0.0
etat = AVANCE
settle = 0
ev_prev = cible_dist
ea_prev = cible_angle
integ_v = integ_w = 0.0
t_prev = running_time()
display.show(Image.ARROW_N)

while True:
    if button_b.is_pressed():       # arret d'urgence
        move(0, 0)
        display.show(Image.NO)
        break

    t = running_time()
    dt = (t - t_prev) / 1000.0
    t_prev = t
    if dt <= 0:
        dt = 0.001

    update_pos(dt)
    err_v, err_a = asservir(dt, etat)
    avancer_machine(err_v, err_a)
    sleep(10)                        # cadence ~100 Hz
