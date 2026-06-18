# groupe 1 Lucas et Hugo
from microbit import *
import radio
import math

# -------------------- Reseau radio ------------------------------------
GROUP = 42                         # meme groupe que hub.py / app.py

# -------------------- Registres / materiel ----------------------------
ADDR = 0x10
DIR_LEFT, DIR_RIGHT = 0x00, 0x02   # sens : 0 arret / 1 avant / 2 recule
SPD_LEFT, SPD_RIGHT = 0x00, 0x02   # on ecrit [reg, sens, vitesse]
ENCODERS = 0x04                    # 4 octets : G=o0<<8|o1  D=o2<<8|o3 (magnitude)
FORWARD, BACKWARD = 1, 2

# -------------------- Geometrie (pour l'ODOMETRIE seulement) ----------
R = 0.0215                         # rayon roue (m)
M_PAR_IMP = (2 * math.pi * R) / 78.0   # metres par impulsion (= main_carre)
L = 0.085                           # ecartement des roues / VOIE (m)

# Sens de rotation : la camera donne l'angle en repere IMAGE (y vers le bas),
# inverse du sens physique des roues -> on inverse la commande de rotation ET
# l'odometrie de cap pour rester coherent. Si le robot tourne du MAUVAIS cote
# (s'eloigne de la balle au lieu de la viser), mets SENS_ROT = 1.
SENS_ROT = -1

V_MAX = 200                        # commande PWM maxi (saturation finale par roue)

# -------------------- PID AVANCE -> cmd_v  (repris de main_carre) ------
KP_D = 1100.0
KI_D = 2000.0
KD_D = 180.0
ID_MAX = 0.06                      # borne integrale
ID_ZONE = 0.05                     # integrale active sous 5 cm
VMIN_D = 45                        # demarrage : vaincre les frottements
VCMD_D_MAX = 200                   # bride la commande d'avance

# -------------------- PID ROTATION -> cmd_w (repris de main_carre) -----
KP_A = 250.0
KI_A = 300.0
KD_A = 200.0
IA_MAX = 0.06
IA_ZONE = math.radians(6.0)
VCMD_A_MAX = 80                    # bride la commande de rotation (rotation douce)
SLEW_A = 300.0                     # rampe anti a-coups (unites / s)
DFILT_A = 0.8                      # filtre du terme derive (0=brut -> 1=lisse)

# -------------------- Anticipation d'inertie (repris de poin) ---------
# On retranche de l'erreur le depassement prevu = vitesse * temps d'inertie,
# pour freiner AVANT d'atteindre la cible (visee + arret plus nets).
TEMPS_INERTIE_MS = 180
WSTAB = math.radians(30.0)         # vitesse de rotation max pour declarer "aligne"

# -------------------- Validation de phase + frappe --------------------
TOL_ANGLE = math.radians(3.0)      # |err cap| < 3 deg -> rotation terminee
SETTLE_N = 3                       # nb de cycles stables avant de valider
REORIENT_ANGLE = math.radians(20.0)  # en AVANCE, si le cap derape -> re-vise
KICK_DIST = 0.10                   # a 10 cm de la balle -> on declenche la frappe
FRAPPE_MS = 400                    # duree de l'impulsion plein gaz (ms)
V_KICK = V_MAX                     # vitesse de frappe (plein gaz)
REARM_DIST = 0.15                  # apres FINI, si la balle est >15 cm -> on recommence

# -------------------- Etats de la machine -----------------------------
ATTENTE, TOURNE, AVANCE, FRAPPE, FINI = 0, 1, 2, 3, 4

# -------------------- Etat global -------------------------------------
x = 0.0                            # position X robot (m, repere terrain)
y = 0.0                            # position Y robot (m, repere terrain)
angle = 0.0                        # orientation robot (rad)
distance = 0.0                     # longueur de chemin parcourue (m, debug)

XB = None                          # abscisse balle (m) ; None tant qu'inconnue
YB = None                          # ordonnee balle (m)
pose_ok = False                    # a-t-on deja recu une pose "R" ?

etat = ATTENTE
settle = 0
kick_t0 = 0                        # instant de debut de frappe (ms)

gp = dp = 0                        # encodeurs precedents
ed_prev = 0.0                      # erreur avance precedente
integ_d = 0.0                      # integrale avance
ea_prev = 0.0                      # erreur cap precedente
integ_a = 0.0                      # integrale cap
cmdw_prev = 0.0                    # commande rotation precedente (rampe)
derivA_filt = 0.0                  # derive cap filtree
recal = False                      # demande de reset des termes derives (apres recalage)
v_est = 0.0                        # vitesse lineaire estimee (m/s)
w_est = 0.0                        # vitesse de rotation estimee (rad/s)


# ==================== Couche materielle (I2C protege) ================
def i2c_ecrire(data):
    # ecriture I2C protegee : un glitch ne doit pas tuer la boucle
    try:
        i2c.write(ADDR, bytes(data))
        return True
    except OSError:
        return False


def i2c_lire(reg, n):
    # lecture I2C protegee : renvoie None si echec
    try:
        i2c.write(ADDR, bytes([reg]))
        return i2c.read(ADDR, n)
    except OSError:
        return None


def lire_encodeurs():
    d = i2c_lire(ENCODERS, 4)
    if d is None or len(d) < 4:
        return None
    return (d[0] << 8 | d[1], d[2] << 8 | d[3])


def signe_roue(reg):
    d = i2c_lire(reg, 1)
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
    # une roue : cmd signe -> sens + vitesse, sature a V_MAX.
    if cmd > V_MAX:
        cmd = V_MAX
    elif cmd < -V_MAX:
        cmd = -V_MAX
    if cmd >= 0:
        sens, v = FORWARD, int(cmd)
    else:
        sens, v = BACKWARD, int(-cmd)
    i2c_ecrire([reg, sens, v])


# ==================== CINEMATIQUE INVERSE : move ======================
def move(cmd_v, cmd_w):
    # modele unicycle (constantes geometriques absorbees dans les gains PID)
    cmd_w = SENS_ROT * cmd_w        # cap camera (y bas) -> sens physique des roues
    _set_roue(SPD_LEFT, cmd_v - cmd_w)
    _set_roue(SPD_RIGHT, cmd_v + cmd_w)


# ==================== CINEMATIQUE DIRECTE : odometrie ================
def update_pos(dt):
    # propage x, y, angle entre deux recalages camera (a partir des encodeurs)
    global gp, dp, x, y, angle, distance, v_est, w_est
    enc = lire_encodeurs()
    if enc is None:
        return                       # lecture ratee : on garde la derniere pose
    g, d = enc
    dg = abs(delta16(g, gp)) * signe_roue(DIR_LEFT)
    dd = abs(delta16(d, dp)) * signe_roue(DIR_RIGHT)
    gp, dp = g, d
    dist_g = dg * M_PAR_IMP          # roue GAUCHE (m)
    dist_d = dd * M_PAR_IMP          # roue DROITE (m)

    d_centre = (dist_g + dist_d) / 2.0      # = v * dt
    d_angle = SENS_ROT * (dist_d - dist_g) / L   # = w * dt (repere camera, y bas)

    x += d_centre * math.cos(angle + d_angle / 2.0)
    y += d_centre * math.sin(angle + d_angle / 2.0)
    angle += d_angle
    distance += d_centre

    # vitesses estimees -> servent a l'anticipation d'inertie
    v_est = d_centre / dt
    w_est = d_angle / dt


# ==================== Outils ==========================================
def wrap(a):
    # ramene un angle dans [-pi, pi]
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ==================== Reception radio ================================
def traiter_radio(msg):
    # met a jour la pose robot (R) et la cible balle (T) depuis la camera
    global x, y, angle, XB, YB, pose_ok, recal
    parts = str(msg).strip().split(",")
    if len(parts) < 2:
        return
    if parts[0] == "R" and len(parts) >= 4:
        # RECALAGE : la camera fait foi sur la pose absolue du robot
        x = float(parts[1])
        y = float(parts[2])
        angle = math.radians(float(parts[3]))
        pose_ok = True
        recal = True                # evite un pic de derivee au prochain PID
    elif parts[0] == "T" and len(parts) >= 3:
        XB = float(parts[1])
        YB = float(parts[2])
    # "B,bx,by" (pixels) : ignore ici, sert seulement a l'affichage matrice


def lire_cible():
    # erreurs LIVE vers la balle : distance restante et cap a viser
    dx = XB - x
    dy = YB - y
    dist = math.sqrt(dx * dx + dy * dy)
    err_a = wrap(math.atan2(dy, dx) - angle)
    return dist, err_a


# ==================== PID AVANCE -> cmd_v ============================
def pid_avance(err_d, dt, actif):
    # actif=False (etat TOURNE) -> on n'avance pas du tout (cmd_v = 0)
    # err_d = distance restante jusqu'a la balle (toujours >= 0)
    global ed_prev, integ_d
    if not actif:
        integ_d = 0.0
        ed_prev = err_d
        return 0.0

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
    return cmd_v


# ==================== PID ROTATION -> cmd_w =========================
def pid_rotation(err_a, dt):
    global ea_prev, integ_a, cmdw_prev, derivA_filt
    if abs(err_a) < IA_ZONE:          # integrale conditionnelle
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
    return cmd_w


# ==================== Machine a etats ===============================
def asservir(dt):
    global etat, settle, kick_t0, recal, ed_prev, ea_prev, derivA_filt

    # tant qu'on n'a pas de pose ET de balle -> on attend a l'arret
    if not pose_ok or XB is None or YB is None:
        move(0, 0)
        display.show(Image.DIAMOND_SMALL)
        return

    dist, err_a = lire_cible()

    # anticipation d'inertie : erreurs "corrigees" envoyees aux PID (on freine
    # avant la cible). Les transitions d'etat utilisent les erreurs REELLES.
    inertie_a = abs(w_est) * (TEMPS_INERTIE_MS / 1000.0)
    inertie_d = abs(v_est) * (TEMPS_INERTIE_MS / 1000.0)
    err_a_cmd = err_a - inertie_a if err_a >= 0 else err_a + inertie_a
    err_d_cmd = dist - inertie_d
    if err_d_cmd < 0.0:
        err_d_cmd = 0.0

    # apres un recalage camera : on reinitialise les termes derives pour
    # ne pas reagir au "saut" de pose (sinon pic sur deriv).
    if recal:
        ed_prev = err_d_cmd
        ea_prev = err_a_cmd
        derivA_filt = 0.0
        recal = False

    if etat == ATTENTE:
        etat = TOURNE
        settle = 0

    if etat == TOURNE:
        display.show(Image.ARROW_E)
        cmd_w = pid_rotation(err_a_cmd, dt)
        move(0.0, cmd_w)            # cmd_v = 0 : on tourne sur place
        # aligne ET quasi immobile en rotation -> phase stable
        if abs(err_a) < TOL_ANGLE and abs(w_est) < WSTAB:
            settle += 1
            if settle >= SETTLE_N:
                settle = 0
                etat = AVANCE
        else:
            settle = 0

    elif etat == AVANCE:
        display.show(Image.ARROW_N)
        # cap derape (balle deplacee / depassement) -> on re-vise
        if abs(err_a) > REORIENT_ANGLE:
            settle = 0
            etat = TOURNE
            return
        # assez proche et aligne -> on FRAPPE
        if dist < KICK_DIST:
            kick_t0 = running_time()
            etat = FRAPPE
            return
        cmd_v = pid_avance(err_d_cmd, dt, True)
        cmd_w = pid_rotation(err_a_cmd, dt)
        move(cmd_v, cmd_w)

    elif etat == FRAPPE:
        display.show(Image.ARROW_N)
        # impulsion plein gaz tout droit : on traverse la balle
        move(V_KICK, 0.0)
        if running_time() - kick_t0 >= FRAPPE_MS:
            move(0, 0)
            etat = FINI

    else:  # FINI
        move(0, 0)
        display.show(Image.YES)
        # la balle a ete repoussee : si elle est de nouveau loin, on relance
        if dist > REARM_DIST:
            settle = 0
            etat = TOURNE


# ==================== Programme =======================================
radio.config(group=GROUP, power=7)
radio.on()
sleep(500)

# baseline encodeurs : on insiste jusqu'a une lecture valide
enc = lire_encodeurs()
while enc is None:
    sleep(100)
    enc = lire_encodeurs()
gp, dp = enc
move(0, 0)
t_prev = running_time()

while True:
    # 1) on vide la file radio (garde la derniere pose/cible recue)
    msg = radio.receive()
    while msg is not None:
        traiter_radio(msg)
        msg = radio.receive()

    # 2) cadence / dt
    t = running_time()
    dt = (t - t_prev) / 1000.0
    t_prev = t
    if dt <= 0:
        dt = 0.001

    # 3) odometrie (propage la pose entre deux recalages camera)
    update_pos(dt)

    # 4) asservissement
    asservir(dt)

    sleep(10)                        # cadence ~100 Hz
