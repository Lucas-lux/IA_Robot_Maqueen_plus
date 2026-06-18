# ======================================================================
#  ROBOT TELECOMMANDE - PAIRE 2 (micro:bit "follower", SUR le Maqueen)
#  Identique a radio_robot.py MAIS sur group=43
#  -> n'ecoute QUE la telecommande de la paire 2 (radio_telecommande_p2.py).
#
#  Reutilise la couche bas niveau : _set_roue() + move(cmd_v, cmd_w).
#  Recoit "cmd_v,cmd_w" par radio et l'applique directement aux roues.
#  WATCHDOG : plus de message depuis TIMEOUT ms -> arret moteurs.
# ======================================================================
from microbit import *
import radio
import music                       # buzzer (klaxon) sur la broche P0

# -------------------- Couche materielle -------------------------------
ADDR = 0x10
SPD_LEFT, SPD_RIGHT = 0x00, 0x02
FORWARD, BACKWARD = 1, 2
V_MAX = 200                        # saturation finale par roue


def _set_roue(reg, cmd):
    if cmd > V_MAX:
        cmd = V_MAX
    elif cmd < -V_MAX:
        cmd = -V_MAX
    if cmd >= 0:
        sens, v = FORWARD, int(cmd)
    else:
        sens, v = BACKWARD, int(-cmd)
    i2c.write(ADDR, bytes([reg, sens, v]))


def move(cmd_v, cmd_w):
    # modele unicycle : roue = avance +/- rotation
    _set_roue(SPD_LEFT, cmd_v - cmd_w)
    _set_roue(SPD_RIGHT, cmd_v + cmd_w)


# -------------------- Radio -------------------------------------------
radio.config(group=43, power=7)    # PAIRE 2 : group=43 (meme que sa telecommande)
radio.on()

TIMEOUT = 400                      # ms sans message -> arret de securite

# ==================== ACTIONS / EMOTES pre-programmees ================
# Chaque action est jouee LOCALEMENT sur le robot (timing fiable). Pendant
# qu'elle se joue, le robot ignore les fleches puis reprend la main.
# Reglages a ajuster librement (vitesses en PWM, durees en ms).
FULL = 200                         # pleine vitesse (= V_MAX)
SPIN_MS = 900                      # 360 sur place -> A CALIBRER pour un tour pile


def spin360():                     # A : toupie sur place
    display.show(Image.DIAMOND)
    move(0, FULL)
    sleep(SPIN_MS)
    move(0, 0)


def coup_de_tete():                # Z : avant/arriere sec, plein pot
    display.show(Image.SKULL)
    for _ in range(2):
        move(FULL, 0)
        sleep(170)
        move(-FULL, 0)
        sleep(150)
    move(0, 0)


def recul_sec():                   # E : recule d'un coup
    display.show(Image.ARROW_S)
    move(-FULL, 0)
    sleep(350)
    move(0, 0)


def double_avance():               # R : avance 2x vite et fort
    display.show(Image.ARROW_N)
    for _ in range(2):
        move(FULL, 0)
        sleep(230)
        move(0, 0)
        sleep(110)


def bouge_fesses():                # W : remue gauche/droite sur place
    display.show(Image.DUCK)
    for _ in range(4):
        move(0, 150)
        sleep(130)
        move(0, -150)
        sleep(130)
    move(0, 0)


def emote_x():                     # X : tremblote excitee (vibre sur place)
    display.show(Image.SURPRISED)
    for _ in range(8):
        move(120, 0)
        sleep(60)
        move(-120, 0)
        sleep(60)
    move(0, 0)


def emote_c():                     # C : tour d'honneur (720, celebration)
    display.show(Image.HEART)
    move(0, FULL)
    sleep(SPIN_MS * 2)
    move(0, 0)


def pressing():                    # P : charge agressive vers l'avant
    display.show(Image.ANGRY)
    for _ in range(3):
        move(FULL, 40)
        sleep(200)
        move(FULL, -40)
        sleep(200)
    move(0, 0)


def defense():                     # T : recule puis BALAYE large la zone
    display.show(Image.MEH)
    move(-150, 0)                  # recule pour prendre du champ
    sleep(250)
    move(0, 0)
    sleep(80)
    for _ in range(2):             # grands balayages gauche <-> droite
        move(0, 170)               # balaye a gauche
        sleep(420)
        move(0, -170)              # balaye a droite
        sleep(420)
    move(0, 0)


def klaxon():                      # K : klaxon de la voiture (buzzer P0)
    display.show(Image.MUSIC_QUAVER)
    for _ in range(2):
        music.pitch(440, 220)      # "honk"
        music.pitch(350, 260)      # "...honk"  (deux tons = klaxon)
        sleep(80)


def coup_gauche():                 # Q : petit coup sec a GAUCHE
    display.show(Image.ARROW_W)
    move(0, 170)                   # cmd_w > 0 = gauche
    sleep(130)
    move(0, 0)


def coup_droite():                 # S : petit coup sec a DROITE
    display.show(Image.ARROW_E)
    move(0, -170)                  # cmd_w < 0 = droite
    sleep(130)
    move(0, 0)


# Theme Super Mario Bros (intro) : (frequence_Hz, division)
# division 4=noire, 8=croche... ; NEGATIVE = note pointee (x1.5) ; 0 Hz = silence
MARIO = (
    (659, 8), (659, 8), (0, 8), (659, 8), (0, 8), (523, 8), (659, 8),
    (784, 4), (0, 4), (392, 8), (0, 4),
    (523, -4), (392, 8), (0, 4), (330, -4),
    (440, 4), (494, 4), (466, 8), (440, 4),
    (392, -8), (659, -8), (784, -8), (880, 4), (698, 8), (784, 8),
    (0, 8), (659, 4), (523, 8), (587, 8), (494, -4),
)


def mario_theme():                 # M : debut du theme de Super Mario Bros
    display.show(Image.MUSIC_CROTCHET)
    wholenote = 1200               # (60000*4)/tempo, tempo = 200
    for freq, div in MARIO:
        if div > 0:
            dur = wholenote // div
        else:
            dur = (wholenote // -div) * 3 // 2     # note pointee = x1.5
        if freq == 0:
            sleep(dur)             # silence
        else:
            music.pitch(freq, dur * 9 // 10)       # joue 90% de la note
            sleep(dur // 10)       # 10% de pause (articulation)
    display.clear()


# code (cmd_v) recu par radio -> fonction a jouer
ACTIONS = {
    1000: spin360,
    1001: coup_de_tete,
    1002: recul_sec,
    1003: double_avance,
    1004: bouge_fesses,
    1005: emote_x,
    1006: emote_c,
    1007: pressing,
    1008: defense,
    1009: klaxon,
    1010: coup_gauche,
    1011: coup_droite,
    1012: mario_theme,
}


last_rx = running_time()
display.show(Image.HAPPY)

while True:
    msg = radio.receive()
    if msg is not None:
        # message attendu : "cmd_v,cmd_w"
        if "," in msg:
            try:
                a, b = msg.split(",")
                cmd_v = int(a)
                cmd_w = int(b)
                if cmd_v in ACTIONS:          # touche d'action -> choregraphie
                    ACTIONS[cmd_v]()
                else:
                    move(cmd_v, cmd_w)
                    if cmd_v == 0 and cmd_w == 0:
                        display.show(Image.SQUARE_SMALL)
                    else:
                        display.show(Image.ARROW_N if cmd_v >= 0
                                     else Image.ARROW_S)
                last_rx = running_time()
            except Exception:
                pass               # message malforme -> on ignore

    # WATCHDOG : plus de signal -> on coupe tout
    if running_time() - last_rx > TIMEOUT:
        move(0, 0)
        display.show(Image.NO)

    sleep(10)
