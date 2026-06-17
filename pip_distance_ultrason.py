from microbit import *
import machine
import math

# ======================================================================
#  ASSERVISSEMENT DE POSITION - Maqueen Plus V2  (registre I2C 0x10)
#
#  Comportement : le robot avance jusqu'a CIBLE metres puis TIENT la
#  position. Pousse-le ou tire-le a la main : il recalcule en direct la
#  distance parcourue et revient de force a la cible.
#
#  Une SEULE boucle PD qui vise CIBLE en permanence :
#    - au depart position = 0  -> erreur = +1 m -> il avance
#    - on le pousse            -> position change -> erreur != 0 -> il corrige
#
#  --- Lecture du sens REEL (ce qui manquait) ---
#  D'apres l'IRD de la carte :
#    registre 0 = sens moteur GAUCHE,  registre 2 = sens moteur DROIT
#    octet de sens : 0 = arret, 1 = avant, 2 = recule
#  On combine ce sens (signe) avec le nombre d'impulsions des encodeurs
#  (registre 4, magnitude) -> position SIGNEE :
#       position += sens * impulsions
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
CIBLE = 1.0  # objectif (m)

KP = 1100.0  # raideur du ressort (commande / metre d'erreur)
KI = 2000.0  # gain integral (tue l'erreur residuelle / frottement)
KD = 180.0  # amortissement (evite l'oscillation)
I_MAX = 0.06  # borne de l'integrale (anti-emballement)
I_ZONE = 0.03  # l'integrale n'agit que sous 3 cm d'ecart
V_MAX = 200  # commande maxi
V_MIN = 30  # mini pour vaincre le frottement
ZONE_MORTE = 0.006  # |err| < 6 mm -> considere arrive
ZONE_REVEIL = 0.010  # repart des 10 mm d'ecart (hysteresis serree)

# -------------------- Capteur ultrason (Maqueen Plus V2) --------------
TRIG = pin8  # P8 : impulsion de declenchement
ECHO = pin12  # P12 : echo retour
DIST_OBSTACLE = 20.0  # cm : en-deca le robot s'arrete
# Timeout court : on n'ecoute que jusqu'a ~30 cm (1800 us aller-retour).
# Au-dela = pas d'obstacle proche -> la mesure rend la main tout de suite
# au lieu de bloquer 23 ms et de ralentir l'asservissement.
ECHO_TIMEOUT = 1800  # us

# -------------------- Etat global -------------------------------------
position = 0.0  # position signee (m)
gp = dp = 0  # encodeurs precedents
err_prev = 0.0  # erreur du cycle precedent (pour la derivee)
integ = 0.0  # accumulateur integral
en_butee = False  # True = arrive/immobile (hysteresis)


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


def lire_distance():
    # Renvoie la distance en cm mesuree par l'ultrason, ou 999 si rien
    # n'est detecte (echo absent / hors portee).
    TRIG.write_digital(0)
    TRIG.write_digital(1)  # impulsion de declenchement
    TRIG.write_digital(0)
    duree = machine.time_pulse_us(ECHO, 1, ECHO_TIMEOUT)
    if duree < 0:  # timeout : aucun echo
        return 999.0
    # distance = (duree * vitesse_son) / 2 ; 0.0343 cm/us, aller-retour
    return duree * 0.0343 / 2.0


def moteur(x):
    # x signe : >0 avant, <0 arriere, 0 arret. Meme consigne aux 2 roues.
    if x > V_MAX:
        x = V_MAX
    elif x < -V_MAX:
        x = -V_MAX
    if x > 0:
        sens, v = FORWARD, int(x)
    elif x < 0:
        sens, v = BACKWARD, int(-x)
    else:
        sens, v = FORWARD, 0
    i2c.write(ADDR, bytes([SPD_LEFT, sens, v]))
    i2c.write(ADDR, bytes([SPD_RIGHT, sens, v]))


# ==================== Odometrie signee ================================
def update_position():
    global gp, dp, position
    g, d = lire_encodeurs()
    # impulsions parcourues par chaque roue (magnitude) * sens REEL de la roue
    dg = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    dd = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d
    position += ((dg + dd) / 2.0) * M_PAR_IMP


# ==================== Regulateur PID ==================================
def asservir(dt):
    global err_prev, en_butee, integ
    err = CIBLE - position

    # hysteresis serree : s'arrete a ZONE_MORTE, repart des ZONE_REVEIL
    # -> pas de tremblement permanent, mais corrige les petits ecarts.
    if en_butee:
        if abs(err) > ZONE_REVEIL:
            en_butee = False
    elif abs(err) < ZONE_MORTE:
        en_butee = True

    if en_butee:
        err_prev = err
        integ = 0.0  # au repos on purge l'integrale
        moteur(0)
        display.show(Image.HEART)
        return

    # integrale CONDITIONNELLE : seulement pres de la cible. Loin, on la
    # garde a zero -> ressort pur (P+D), retour vif et sans emballement
    # pendant qu'on retient le robot a la main.
    if abs(err) < I_ZONE:
        integ += err * dt
        if integ > I_MAX:
            integ = I_MAX
        elif integ < -I_MAX:
            integ = -I_MAX
    else:
        integ = 0.0

    # PID : proportionnel + integral (residuel) + derive (amortit)
    deriv = (err - err_prev) / dt if dt > 0 else 0.0
    cmd = KP * err + KI * integ + KD * deriv
    err_prev = err

    # seuil de demarrage : sous V_MIN le moteur ne tourne pas
    if 0 < cmd < V_MIN:
        cmd = V_MIN
    elif -V_MIN < cmd < 0:
        cmd = -V_MIN

    moteur(cmd)
    display.show(Image.ARROW_N if err > 0 else Image.ARROW_S)


# ==================== Programme =======================================
# Pose le robot sur la ligne de depart, appuie sur A pour lancer.
display.scroll("GO")
while not button_a.is_pressed():
    sleep(20)

gp, dp = lire_encodeurs()  # baseline encodeurs
position = 0.0
err_prev = CIBLE
integ = 0.0
t_prev = running_time()
U = 999.0  # derniere distance ultrason connue (999 = rien devant)
t_capteur = t_prev  # date de la derniere mesure ultrason
display.show(Image.ARROW_N)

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

    update_position()  # odometrie a jour a CHAQUE tour (boucle rapide)

    # L'ultrason est LENT (il bloque le temps de l'echo). On ne le mesure
    # donc que ~6 fois/seconde et on garde la derniere valeur entre-temps :
    # ainsi l'asservissement, lui, tourne a pleine vitesse a chaque tour.
    if t - t_capteur > 150:
        t_capteur = t
        U = lire_distance()

    # --- securite obstacle : on coupe les moteurs si quelque chose est proche
    # U == 999 -> aucun echo (hors portee), ce n'est PAS un obstacle.
    if 0 < U < DIST_OBSTACLE:
        moteur(0)
        integ = 0.0  # on purge l'integrale pendant l'arret
        display.show(Image.SKULL)
    else:
        asservir(dt)

    sleep(10)  # cadence ~100 Hz
