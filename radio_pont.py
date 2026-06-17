# ======================================================================
#  SOLUTION 1 - PARTIE MICRO:BIT "PONT"
#  A flasher sur la carte branchee en USB au PC (l'ancienne telecommande).
#
#  Role : lire l'USB (pc_clavier.py) -> relayer en RADIO au robot.
#  Le robot (radio_robot.py) ne change pas : meme group=42.
#
#  LECTURE ROBUSTE : on accumule les octets dans un tampon, on ne traite
#  que les LIGNES COMPLETES (terminees par '\n'), on VALIDE les nombres,
#  puis on renvoie une chaine PROPRE "v,w". Plus de ligne coupee jetee
#  -> les messages negatifs (recul) passent comme les autres.
# ======================================================================
from microbit import *
import radio

uart.init(baudrate=115200)         # USB <-> PC, meme vitesse que pc_clavier.py
radio.config(group=42, power=7)    # meme group que le robot (radio_robot.py)
radio.on()

display.show(Image.ARROW_E)        # pont pret
buf = ""                           # tampon des octets recus
prev = None

while True:
    if uart.any():
        data = uart.read()         # lit TOUS les octets dispo
        if data:
            buf += str(data, "utf-8")

            # traiter toutes les lignes COMPLETES, garder le reste en tampon
            while "\n" in buf:
                ligne, buf = buf.split("\n", 1)
                ligne = ligne.strip()
                if "," in ligne:
                    try:
                        a, b = ligne.split(",")
                        v = int(a)               # valide -> -150 reste -150
                        w = int(b)
                        radio.send(str(v) + "," + str(w))   # renvoi PROPRE
                        if (v, w) != prev:
                            if v == 0 and w == 0:
                                display.show(Image.SQUARE_SMALL)
                            else:
                                display.show(Image.ARROW_N if v >= 0
                                             else Image.ARROW_S)
                            prev = (v, w)
                    except Exception:
                        pass         # ligne invalide -> on ignore
