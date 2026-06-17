from microbit import *

# ======================================================================
#  SUIVI DE LIGNE - PID classique (vitesse de base + correction)
#  Maqueen Plus V2, pilote en I2C direct (compatible uflash).
#
#  3 capteurs digitaux : g (gauche), c (centre), d (droite), valant
#  0 (blanc) ou 1 (noir). On en deduit une erreur discrete -2..+2,
#  le PID calcule une correction, et chaque roue = VITESSE_BASE +/- corr.
# ======================================================================

# -------------------- Materiel ----------------------------------------
ADDR = 0x10
REG_M1, REG_M2 = 0x00, 0x02        # moteurs gauche / droit : [reg, sens, vitesse]
FORWARD, BACKWARD = 1, 2
REG_LIGNE = 0x1D                   # etat (0/1) des capteurs de ligne (V2)

# -------------------- Constantes PID (a ajuster) ----------------------
Kp = 35     # Proportionnel : reactivite
Ki = 0.05   # Integral : elimine le biais long terme (avec parcimonie)
Kd = 18     # Derive : anti-oscillation

VITESSE_BASE = 90                  # vitesse moteurs en ligne droite (0-240)
erreur_precedente = 0
integrale = 0


# -------------------- Couche materielle -------------------------------
def lire_capteurs():
    """Lit les 3 capteurs avant. Renvoie (g, c, d), chacun 0 (blanc) ou 1 (noir)."""
    i2c.write(ADDR, bytes([REG_LIGNE]))
    state = i2c.read(ADDR, 1)[0]
    # Sur ce robot le bit vaut 1 sur le BLANC et 0 sur le NOIR -> on inverse
    # pour que 1 = noir (ligne) comme attendu par calcul_erreur().
    g = 0 if (state & 0x08) else 1   # L1 (gauche)
    c = 0 if (state & 0x04) else 1   # M  (centre)
    d = 0 if (state & 0x02) else 1   # R1 (droite)
    return g, c, d


def moteur(reg, vitesse):
    """Applique une vitesse signee (-240..240) a un moteur : sens + amplitude."""
    vitesse = max(-240, min(240, int(vitesse)))
    if vitesse >= 0:
        i2c.write(ADDR, bytes([reg, FORWARD, vitesse]))
    else:
        i2c.write(ADDR, bytes([reg, BACKWARD, -vitesse]))


def arret():
    moteur(REG_M1, 0)
    moteur(REG_M2, 0)


# -------------------- Erreur de ligne ---------------------------------
def calcul_erreur(g, c, d):
    """Convertit les 3 capteurs en erreur centree sur 0.
       g, c, d : 0 (blanc) ou 1 (noir)"""
    if g == 1 and c == 0 and d == 0: return -2
    if g == 1 and c == 1 and d == 0: return -1
    if g == 0 and c == 1 and d == 0: return  0
    if g == 0 and c == 1 and d == 1: return  1
    if g == 0 and c == 0 and d == 1: return  2
    if g == 1 and c == 1 and d == 1: return  0   # intersection
    return None                                  # ligne perdue


# -------------------- Programme principal -----------------------------
while True:
    g, c, d = lire_capteurs()
    erreur = calcul_erreur(g, c, d)

    if erreur is None:
        # Ligne perdue : on s'arrete (ou on pourrait tourner pour la retrouver)
        arret()
        continue

    # Calcul PID
    integrale = integrale + erreur
    derivee = erreur - erreur_precedente
    correction = Kp * erreur + Ki * integrale + Kd * derivee

    # Une roue accelere, l'autre ralentit
    vit_g = max(-240, min(240, VITESSE_BASE + correction))
    vit_d = max(-240, min(240, VITESSE_BASE - correction))

    moteur(REG_M1, vit_g)
    moteur(REG_M2, vit_d)

    erreur_precedente = erreur
    sleep(10)                       # frequence boucle ~100 Hz
