from microbit import *
import math

# ======================================================================
#  ASSERVISSEMENT D'ANGLE - Maqueen Plus V2  (registre I2C 0x10)
#
#  Comportement : le robot tourne sur lui-meme jusqu'a CIBLE degres
#  (90 par defaut) puis TIENT le cap. Tourne-le a la main : il recalcule
#  en direct son orientation et revient de force a l'angle vise, avec le
#  meme effet "ressort" que la version position, mais sur l'ANGLE.
#
#  --- Rotation sur place (differentiel) ---
#  Pour tourner sans avancer, les deux roues vont en sens OPPOSES :
#    - virage CCW (sens trigo, +) : roue GAUCHE recule, roue DROITE avance
#    - virage CW  (sens horaire, -): roue GAUCHE avance, roue DROITE recule
#
#  --- Lecture de l'angle par odometrie ---
#  Chaque roue parcourt une distance signee (sens reel * impulsions).
#  Pour une rotation sur place d'angle t (rad) :
#       dist_droite - dist_gauche = VOIE * t
#  d'ou :
#       angle += (dist_droite - dist_gauche) / VOIE
#  VOIE = ecartement entre les deux roues (a mesurer a la regle !).
# ======================================================================

# -------------------- Registres / materiel ----------------------------
ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02  # sens : 0 arret / 1 avant / 2 recule
SPD_LEFT, SPD_RIGHT = 0x00, 0x02  # on ecrit [reg, sens, vitesse]
ENCODERS = 0x04  # 4 octets : G=o0<<8|o1  D=o2<<8|o3 (magnitude)
FORWARD, BACKWARD = 1, 2

# -------------------- Calibration / reglages --------------------------
R = 0.0215  # rayon roue (m)
M_PAR_IMP = (2 * math.pi * R) / 78.0  # metres par impulsion (a affiner a la regle)
VOIE = 0.10  # ecartement des roues (m) -- A CALIBRER !
#   trop grand -> il s'arrete avant 90
#   trop petit -> il depasse 90
CIBLE = math.radians(125.0)  # objectif (rad) -> 90 degres

KP = 250.0  # raideur du ressort (commande / rad d'erreur)
#   baisse -> plus mou, moins d'overshoot
KI = 300.0  # gain integral (tue l'erreur residuelle / frottement)
#   baisse -> moins de "chasse" autour de l'angle
KD = 200.0  # amortissement (evite l'oscillation)
#   monte -> calme les oscillations
I_MAX = 0.06  # borne de l'integrale (anti-emballement)
I_ZONE = math.radians(6.0)  # l'integrale n'agit que sous 6 deg d'ecart
V_MAX = 80  # commande maxi -> bride la vitesse de rotation
ZONE_MORTE = math.radians(
    2.5
)  # |err| < 2.5 deg -> on affiche "arrive" (INFO SEULEMENT)
#   ne coupe PAS le moteur : c'est le PID qui decide

# --- Anti a-coups : on lisse la commande envoyee au moteur -------------
SLEW = 300.0  # variation maxi de la commande (unites / seconde)
#   petit -> retour tres doux mais mou
#   grand -> retour vif mais saccade
D_FILTRE = 0.8  # filtre du terme derive (0 = brut, ->1 = tres lisse)
#   amortit les pics quand tu le bouges a la main

# -------------------- Etat global -------------------------------------
angle = 0.0  # orientation signee (rad)
gp = dp = 0  # encodeurs precedents
err_prev = 0.0  # erreur du cycle precedent (pour la derivee)
integ = 0.0  # accumulateur integral
cmd_prev = 0.0  # commande du cycle precedent (pour la rampe)
deriv_filt = 0.0  # terme derive filtre (amortit les pics)


# ==================== Couche materielle ===============================
def lire(reg, n):
    i2c.write(ADDR, bytes([reg]))
    return i2c.read(ADDR, n)


def lire_encodeurs():
    d = lire(ENCODERS, 4)
    return (d[0] << 8 | d[1], d[2] << 8 | d[3])


def lire_sens(reg):
    # registre de direction (adresse 0 ou 2) : 0 arret, 1 avant, 2 recule.
    # La direction est le 1er octet lu a cette adresse (la vitesse est a +1).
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


def moteur(x):
    # x signe : rotation sur place.
    #   x > 0 -> CCW (trigo) : gauche recule, droite avance
    #   x < 0 -> CW (horaire): gauche avance, droite recule
    #   x = 0 -> arret
    # Si le robot tourne du mauvais cote, inverse les deux paires sens_*.
    if x > V_MAX:
        x = V_MAX
    elif x < -V_MAX:
        x = -V_MAX
    v = int(abs(x))
    if x > 0:
        sens_g, sens_d = BACKWARD, FORWARD
    elif x < 0:
        sens_g, sens_d = FORWARD, BACKWARD
    else:
        sens_g, sens_d, v = FORWARD, FORWARD, 0
    i2c.write(ADDR, bytes([SPD_LEFT, sens_g, v]))
    i2c.write(ADDR, bytes([SPD_RIGHT, sens_d, v]))


# ==================== Odometrie d'angle ===============================
def update_angle():
    global gp, dp, angle
    g, d = lire_encodeurs()
    # impulsions parcourues par chaque roue (magnitude) * sens REEL de la roue
    dg = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    dd = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d
    dist_g = dg * M_PAR_IMP
    dist_d = dd * M_PAR_IMP
    # rotation sur place : difference des deux roues / ecartement
    angle += (dist_d - dist_g) / VOIE


# ==================== Regulateur PID ==================================
def asservir(dt):
    global err_prev, integ, cmd_prev, deriv_filt
    # ERREUR D'ANGLE : tout le PID travaille sur cet ecart d'angle (rad).
    err = CIBLE - angle

    # integrale CONDITIONNELLE (anti-windup) : elle n'agit que pres de la
    # cible. Loin, on la garde a zero -> ressort pur (P+D), pas d'emballement
    # quand on retient le robot a la main. Pres du but, c'est ELLE qui monte
    # doucement la commande jusqu'a vaincre le frottement -> elle remplace
    # l'ancien plancher V_MIN, sans empecher la commande de retomber a zero.
    if abs(err) < I_ZONE:
        integ += err * dt
        if integ > I_MAX:
            integ = I_MAX
        elif integ < -I_MAX:
            integ = -I_MAX
    else:
        integ = 0.0

    # derivee de l'erreur d'angle, puis FILTRE passe-bas : on enleve les
    # pics brutaux (bruit encodeur + ton geste de main) qui provoquent les
    # a-coups. deriv_filt suit la derivee mais en douceur.
    deriv = (err - err_prev) / dt if dt > 0 else 0.0
    deriv_filt = D_FILTRE * deriv_filt + (1.0 - D_FILTRE) * deriv
    err_prev = err

    # PID applique a l'ANGLE : P (ressort) + I (residuel) + D filtre (amorti)
    # Quand err -> 0 ET la vitesse -> 0, cmd -> 0 TOUT SEUL : c'est le PID
    # qui arrete le robot, on ne lui dit jamais "stop".
    cmd = KP * err + KI * integ + KD * deriv_filt

    # RAMPE (anti a-coups) : la commande ne peut pas sauter d'un coup, elle
    # ne varie que de SLEW*dt par cycle -> acceleration/freinage progressifs
    # au lieu de claquer a fond. C'est ca qui supprime les saccades.
    dmax = SLEW * dt
    if cmd > cmd_prev + dmax:
        cmd = cmd_prev + dmax
    elif cmd < cmd_prev - dmax:
        cmd = cmd_prev - dmax
    cmd_prev = cmd

    # cmd ~ 0 -> moteur(0) NATURELLEMENT, sans interrupteur force.
    moteur(cmd)

    # affichage INDICATIF seulement (n'agit pas sur la commande)
    if abs(err) < ZONE_MORTE:
        display.show(Image.HEART)
    else:
        display.show(Image.ARROW_W if err > 0 else Image.ARROW_E)


# ==================== Programme =======================================
# Pose le robot, appuie sur A pour lancer (l'orientation de depart = 0).
display.scroll("GO")
while not button_a.is_pressed():
    sleep(20)

gp, dp = lire_encodeurs()  # baseline encodeurs
angle = 0.0
err_prev = CIBLE
integ = 0.0
cmd_prev = 0.0  # la commande part de 0 (rampe propre)
deriv_filt = 0.0
t_prev = running_time()
display.show(Image.ARROW_W)

while True:
    if button_b.is_pressed():  # arret d'urgence
        moteur(0)
        display.show(Image.NO)
        break

    t = running_time()
    dt = (t - t_prev) / 1000.0  # secondes ecoulees depuis le cycle precedent
    t_prev = t
    if dt <= 0:
        dt = 0.001

    update_angle()
    asservir(dt)
    sleep(10)  # cadence ~100 Hz
