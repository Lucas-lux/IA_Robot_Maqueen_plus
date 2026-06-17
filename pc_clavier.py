# ======================================================================
#  SOLUTION 1 - PARTIE PC  (s'execute sur l'ORDINATEUR, pas sur la carte)
#
#  Lit l'ETAT des FLECHES (maintenu = bouge, relache = stop, exactement
#  comme l'accelerometre) et envoie "cmd_v,cmd_w\n" par USB au micro:bit
#  "pont" (radio_pont.py), qui relaie en radio au robot.
#
#  PREREQUIS (une seule fois) :
#       pip install pyserial keyboard
#
#  UTILISATION :
#       python pc_clavier.py            -> detection auto du port COM
#       python pc_clavier.py COM12      -> force le port COM12
#
#  TOUCHES (maintien = action en continu) :
#       HAUT   -> avance
#       BAS    -> recule
#       GAUCHE -> tourne a gauche
#       DROITE -> tourne a droite
#       (HAUT + GAUCHE/DROITE en meme temps -> avance en tournant)
#       Q      -> quitter (envoie stop avant de fermer)
# ======================================================================
import sys
import time
import serial
import serial.tools.list_ports

try:
    import keyboard
except ImportError:
    print("Lib manquante. Fais d'abord :  pip install keyboard")
    sys.exit(1)

BAUD = 115200          # doit etre identique cote micro:bit
V = 150                # vitesse avance/recule NORMALE
W = 70                 # vitesse de rotation NORMALE
V_BOOST = 255          # vitesse avance/recule quand on ACCELERE (ESPACE)
W_BOOST = 120          # vitesse de rotation quand on ACCELERE (ESPACE)
PERIODE = 0.05         # 50 ms : on envoie en continu (~20 Hz)


def trouver_port():
    for p in serial.tools.list_ports.comports():
        texte = (p.description + " " + (p.manufacturer or "")).lower()
        if p.vid == 0x0D28:                      # VID du micro:bit V2
            return p.device
        if "mbed" in texte or "microbit" in texte or "micro:bit" in texte:
            return p.device
    for p in serial.tools.list_ports.comports():
        texte = (p.description + " " + (p.manufacturer or "")).lower()
        if "bluetooth" not in texte and "usb" in texte:
            return p.device
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else trouver_port()
    if port is None:
        print("micro:bit non trouve. Ports disponibles :")
        for p in serial.tools.list_ports.comports():
            print("   ", p.device, "-", p.description)
        print("Relance avec :  python pc_clavier.py COMx")
        return

    ser = serial.Serial(port, BAUD, timeout=0)
    print("Connecte sur", port)
    print("Fleches = piloter (maintien) | ESPACE = accelerer | Q = quitter")

    def pressed(*noms):
        # True si une des variantes de touche est enfoncee (robuste)
        for n in noms:
            try:
                if keyboard.is_pressed(n):
                    return True
            except Exception:
                pass
        return False

    prev = None
    a_prev = False
    try:
        while True:
            if pressed("q"):
                break

            # touche A = 360 sur place pleine vitesse (envoye UNE fois)
            a_now = pressed("a")
            if a_now and not a_prev:
                ser.write(b"1000,0\n")        # 1000 = code special "SPIN"
                print("  -> SPIN 360")
            a_prev = a_now

            haut = pressed("up", "haut")
            bas = pressed("down", "bas")
            gauche = pressed("left", "gauche")
            droite = pressed("right", "droite")
            boost = pressed("space", "espace")

            v, w = (V_BOOST, W_BOOST) if boost else (V, W)

            # --- etat des touches -> commande (cumulatif = diagonales OK) ---
            cmd_v = 0
            cmd_w = 0
            if haut:
                cmd_v += v
            if bas:
                cmd_v -= v           # RECULE
            if gauche:
                cmd_w += w           # tourne a GAUCHE
            if droite:
                cmd_w -= w           # tourne a DROITE

            ser.write((str(cmd_v) + "," + str(cmd_w) + "\n").encode())

            # --- affichage DEBUG : on voit en direct les touches lues ---
            etat = (haut, bas, gauche, droite, boost, cmd_v, cmd_w)
            if etat != prev:
                print("HAUT" if haut else "....",
                      "BAS" if bas else "...",
                      "GAU" if gauche else "...",
                      "DRO" if droite else "...",
                      "BOOST" if boost else ".....",
                      "  ->", cmd_v, cmd_w)
                prev = etat

            time.sleep(PERIODE)
    finally:
        ser.write(b"0,0\n")
        ser.flush()
        ser.close()
        print("Arret. Port ferme.")


if __name__ == "__main__":
    main()
