from microbit import *
import math

# ======================================================================
#  ALLER DE A (depart) A UN POINT B - Maqueen Plus V2  (registre I2C 0x10)
#
#  REPRISE DE LA TECHNIQUE DE main_carre.py (qui marche) :
#  au lieu d'un go-to-goal sur (x, y) -- fragile car x depend du cap donc
#  de L -- on fait du SEQUENTIEL pilote par une machine a etats :
#
#       ETAT TOURNE : on force cmd_v = 0, on tourne sur place pour viser B
#                     (cap_cible = atan2(YB, XB))
#       ETAT AVANCE : cap FIGE sur cap_cible, on avance la distance
#                     euclidienne A->B en comparant la longueur de chemin
#                     `distance` a une consigne `cible_dist`.
#
#  AVANTAGE : `distance` = somme des d_centre ; elle ne depend QUE de
#  M_PAR_IMP (jamais du cap ni de L). L'avance est donc robuste meme si
#  l'odometrie de cap derive un peu.
#
#       pid_avance   -> cmd_v   (regle l'AVANCE,   distance vs cible_dist)
#       pid_rotation -> cmd_w   (regle la ROTATION, angle vs cible_angle)
#  combines par le modele unicycle (differentiel) :
#       roue_gauche = cmd_v - cmd_w
#       roue_droite = cmd_v + cmd_w
# ======================================================================

# -------------------- Registres / materiel ----------------------------
ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02  # sens : 0 arret / 1 avant / 2 recule
SPD_LEFT, SPD_RIGHT = 0x00, 0x02  # on ecrit [reg, sens, vitesse]
ENCODERS = 0x04  # 4 octets : G=o0<<8|o1  D=o2<<8|o3 (magnitude)
FORWARD, BACKWARD = 1, 2

# -------------------- Geometrie (pour l'ODOMETRIE seulement) ----------
R = 0.0215  # rayon roue (m)
M_PAR_IMP = (2 * math.pi * R) / 78.0  # metres par impulsion (= main_carre)
L = 0.085  # ecartement des roues / VOIE (m) (= main_carre)

# -------------------- CIBLE B (a choisir a l'avance) ------------------
#  Repere : A = (0,0), axe X = "devant" au depart, axe Y = "a gauche".
#  Les coordonnees sont en UNITES, et 1 unite = 1 metre (ECHELLE = 1.0).
#  Exemples :
#       (1, 0) -> avance 1.00 m tout droit
#       (0, 1) -> tourne 90 deg a gauche puis avance 1.00 m
#       (2, 0) -> avance 2.00 m tout droit
ECHELLE = 1.0  # metres par unite de coordonnee
XB_U = 1  # abscisse cible (unites)
YB_U = 1  # ordonnee cible (unites)
XB = XB_U * ECHELLE  # abscisse cible (m)
YB = YB_U * ECHELLE  # ordonnee cible (m)

# cible derivee : distance euclidienne A->B et cap pour la viser
DIST_CIBLE = math.sqrt(XB * XB + YB * YB)
CAP_CIBLE = math.atan2(YB, XB)

V_MAX = 200  # commande PWM maxi (saturation finale par roue)

# -------------------- PID AVANCE -> cmd_v   (repris de main_carre) -----
KP_D = 1100.0
KI_D = 2000.0
KD_D = 180.0
ID_MAX = 0.06  # borne integrale
ID_ZONE = 0.05  # integrale active sous 5 cm
VMIN_D = 45  # demarrage : vaincre les frottements
VCMD_D_MAX = 200  # bride la commande d'avance
ZM_DIST = 0.010  # arrive a 10 mm (hysteresis)
REVEIL_DIST = 0.015  # repart a 15 mm (hysteresis)

# -------------------- PID ROTATION -> cmd_w (repris de main_carre) -----
KP_A = 250.0
KI_A = 300.0
KD_A = 200.0
IA_MAX = 0.06
IA_ZONE = math.radians(6.0)
VCMD_A_MAX = 80  # bride la commande de rotation (rotation douce) (= main_carre)
SLEW_A = 300.0  # rampe anti a-coups (unites / s)
DFILT_A = 0.8  # filtre du terme derive (0=brut -> 1=lisse)

# -------------------- Validation de phase (passage au pas suivant) ----
TOL_ANGLE = math.radians(3.0)  # |err cap| < 3 deg -> rotation terminee
SETTLE_N = 3  # nb de cycles stables avant de valider

# -------------------- Etats de la machine -----------------------------
TOURNE, AVANCE, FINI = 0, 1, 2

# -------------------- Etat global -------------------------------------
x = 0.0  # position X (m, info)
y = 0.0  # position Y (m, info)
angle = 0.0  # orientation (rad)
distance = 0.0  # longueur de chemin parcourue (m)

cible_angle = CAP_CIBLE  # cap a viser (rad)
cible_dist = 0.0  # consigne d'avance absolue (fixee a l'entree AVANCE)
etat = TOURNE
settle = 0

gp = dp = 0  # encodeurs precedents
ed_prev = 0.0  # erreur avance precedente
integ_d = 0.0  # integrale avance
en_butee = False  # hysteresis avance (arrive/immobile)
ea_prev = 0.0  # erreur cap precedente
integ_a = 0.0  # integrale cap
cmdw_prev = 0.0  # commande rotation precedente (rampe)
derivA_filt = 0.0  # derive cap filtree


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
    # une roue : cmd signe -> sens + vitesse, sature a V_MAX.
    if cmd > V_MAX:
        cmd = V_MAX
    elif cmd < -V_MAX:
        cmd = -V_MAX
    if cmd >= 0:
        sens, v = FORWARD, int(cmd)
    else:
        sens, v = BACKWARD, int(-cmd)
    i2c.write(ADDR, bytes([reg, sens, v]))


# ==================== CINEMATIQUE INVERSE : move ======================
def move(cmd_v, cmd_w):
    # modele unicycle (constantes geometriques absorbees dans les gains PID)
    _set_roue(SPD_LEFT, cmd_v - cmd_w)
    _set_roue(SPD_RIGHT, cmd_v + cmd_w)


# ==================== CINEMATIQUE DIRECTE : odometrie ================
def update_pos():
    global gp, dp, x, y, angle, distance
    g, d = lire_encodeurs()
    dg = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    dd = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d
    dist_g = dg * M_PAR_IMP  # roue GAUCHE (m)
    dist_d = dd * M_PAR_IMP  # roue DROITE (m)

    d_centre = (dist_g + dist_d) / 2.0  # = v * dt  (NE depend PAS de L)
    d_angle = (dist_d - dist_g) / L  # = w * dt

    x += d_centre * math.cos(angle + d_angle / 2.0)
    y += d_centre * math.sin(angle + d_angle / 2.0)
    angle += d_angle
    distance += d_centre


# ==================== Outils ==========================================
def wrap(a):
    # ramene un angle dans [-pi, pi]
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ==================== PID AVANCE -> cmd_v ============================
def pid_avance(dt, actif):
    # actif=False (etat TOURNE) -> on n'avance pas du tout (cmd_v = 0)
    global ed_prev, integ_d, en_butee
    err_d = cible_dist - distance

    if not actif:
        integ_d = 0.0
        ed_prev = err_d
        return 0.0, err_d

    # hysteresis : arrive a ZM_DIST, repart a REVEIL_DIST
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


# ==================== PID ROTATION -> cmd_w =========================
def pid_rotation(dt):
    global ea_prev, integ_a, cmdw_prev, derivA_filt
    err_a = wrap(cible_angle - angle)

    if abs(err_a) < IA_ZONE:  # integrale conditionnelle
        integ_a += err_a * dt
        integ_a = max(-IA_MAX, min(IA_MAX, integ_a))
    else:
        integ_a = 0.0
    deriv_a = (err_a - ea_prev) / dt if dt > 0 else 0.0
    derivA_filt = DFILT_A * derivA_filt + (1.0 - DFILT_A) * deriv_a
    ea_prev = err_a
    cmd_w = KP_A * err_a + KI_A * integ_a + KD_A * derivA_filt
    cmd_w = max(-VCMD_A_MAX, min(VCMD_A_MAX, cmd_w))
    # rampe anti a-coups
    dmax = SLEW_A * dt
    if cmd_w > cmdw_prev + dmax:
        cmd_w = cmdw_prev + dmax
    elif cmd_w < cmdw_prev - dmax:
        cmd_w = cmdw_prev - dmax
    cmdw_prev = cmd_w
    return cmd_w, err_a


# ==================== Machine a etats (tourner puis avancer) =========
def asservir(dt):
    global etat, cible_dist, settle, en_butee, distance

    # cmd_v : actif seulement en AVANCE. cmd_w : toujours (vise ou tient le cap).
    cmd_v, err_d = pid_avance(dt, etat == AVANCE)
    cmd_w, err_a = pid_rotation(dt)
    move(cmd_v, cmd_w)

    if etat == TOURNE:
        display.show(Image.ARROW_E)
        # cap aligne sur B (stable) -> on fige la consigne d'avance et on avance
        if abs(err_a) < TOL_ANGLE:
            settle += 1
            if settle >= SETTLE_N:
                distance = 0.0  # on repart de zero pour l'avance
                cible_dist = DIST_CIBLE  # consigne = longueur du segment A->B
                en_butee = False
                settle = 0
                etat = AVANCE
        else:
            settle = 0
    elif etat == AVANCE:
        display.show(Image.ARROW_N)
        # arrive a B -> stop definitif
        if en_butee:
            etat = FINI
            move(0, 0)
    else:  # FINI
        move(0, 0)


# ==================== Programme =======================================
# Pose le robot au depart A, oriente vers +X. Demarrage auto apres 3 s.
# (cas (1,0) : CAP_CIBLE = 0 -> la phase TOURNE est franchie tout de suite.)
display.scroll("B")
sleep(3000)  # 3 s d'attente avant de lancer

gp, dp = lire_encodeurs()  # baseline encodeurs
x = y = angle = distance = 0.0
cible_angle = CAP_CIBLE
cible_dist = 0.0
etat = TOURNE
settle = 0
ed_prev = 0.0
ea_prev = wrap(CAP_CIBLE)
integ_d = integ_a = 0.0
en_butee = False
cmdw_prev = 0.0
derivA_filt = 0.0
t_prev = running_time()
display.show(Image.ARROW_E if abs(CAP_CIBLE) > TOL_ANGLE else Image.ARROW_N)

while True:
    t = running_time()
    dt = (t - t_prev) / 1000.0
    t_prev = t
    if dt <= 0:
        dt = 0.001

    update_pos()
    if etat != FINI:
        asservir(dt)
    else:
        move(0, 0)  # reste a l'arret une fois B atteint
        # DEBUG : affiche en boucle la distance reellement estimee (en cm)
        display.scroll(int(distance * 100))

    sleep(10)  # cadence ~100 Hz
