# Desenul static: harta, obstacole, liniile de camp si traiectoria robotului.
import matplotlib
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon, Circle, Rectangle
from matplotlib.path import Path

from maps import get_map
from geometry import closest_on_polygon
from parameters import PARAMETRI, modifica
from planner import deplaseaza_robot

# Viteza animatiei
PASI_PE_CADRU = 1     # cati pasi ai robotului sare animatia la fiecare cadru
INTERVAL_MS = 150      # pauza intre cadre, in milisecunde (mai mare = mai lent)


def grila_distante(harta, rezolutie=80):
    # Pentru fiecare punct al unei grile calculam distanta pana la cel mai apropiat obstacol.
    # Liniile de camp repulsiv sunt curbele pe care aceasta distanta e constanta.
    xmin, xmax, ymin, ymax = harta["bounds"]
    xs = np.linspace(xmin, xmax, rezolutie)
    ys = np.linspace(ymin, ymax, rezolutie)

    distante = np.zeros((rezolutie, rezolutie))
    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            punct = np.array([x, y])
            distante[i, j] = min(closest_on_polygon(punct, poligon)[1]
                                 for poligon in harta["obstacles"])

    # in interiorul obstacolelor nu desenam linii de camp: mascam acele puncte
    X, Y = np.meshgrid(xs, ys)
    puncte = np.column_stack([X.ravel(), Y.ravel()])
    in_obstacol = np.zeros(len(puncte), dtype=bool)
    for poligon in harta["obstacles"]:
        contur = Path(np.vstack([poligon, poligon[0]]))
        in_obstacol |= contur.contains_points(puncte)
    distante = np.ma.masked_where(in_obstacol.reshape(distante.shape), distante)

    return X, Y, distante


def deseneaza(ax, harta, parametri, grila, istoric, status, traiectorie_completa=True):
    X, Y, distante = grila
    d0 = parametri["d0"]
    start, tinta = harta["start"], harta["stop"]
    xmin, xmax, ymin, ymax = harta["bounds"]

    # 1. Linii de camp repulsiv (rosu): distante egale fata de obstacole
    ax.contour(X, Y, distante, levels=[d0 / 3, 2 * d0 / 3, d0],
               colors="#e8503a", linestyles="--", linewidths=1.3)

    # 2. Linii de camp atractiv (verde): cercuri in jurul tintei
    for raza in (2, 4, 6, 8, 10):
        ax.add_patch(Circle(tinta, raza, fill=False, ls="--", lw=1.1, ec="#2e7d32"))

    # 3. Obstacolele
    for poligon in harta["obstacles"]:
        ax.add_patch(Polygon(poligon, closed=True, fc="#a6cdf7", ec="#4a7fb5", lw=1.5, zorder=3))

    # 4. Traiectoria robotului (in animatie o desenam pe masura ce robotul inainteaza)
    if traiectorie_completa:
        pozitii = istoric["pozitii"]
        ax.plot(pozitii[:, 0], pozitii[:, 1], "k-", lw=3, zorder=4)

    # 5. START si STOP
    ax.plot(*start, "o", ms=14, mfc="#4f9a6a", mec="black", zorder=5)
    ax.text(start[0], start[1] + 0.4, "START", ha="center", fontweight="bold")
    ax.plot(*tinta, "h", ms=16, mfc="#f0a030", mec="black", zorder=5)
    ax.text(tinta[0], tinta[1] + 0.4, "STOP", ha="center", fontweight="bold")

    # peretii spatiului de lucru + putina marja, ca robotul lipit de perete sa se vada intreg
    ax.add_patch(Rectangle((xmin, ymin), xmax - xmin, ymax - ymin, fill=False, ec="black", lw=3, zorder=6))
    marja = 0.4
    ax.set_xlim(xmin - marja, xmax + marja)
    ax.set_ylim(ymin - marja, ymax + marja)
    ax.set_aspect("equal")
    ax.set_title("Harta %s: robotul %s  (xi=%.1f, eta=%.1f, d0=%.1f)" % (
        harta["name"], status, parametri["xi"], parametri["eta"], parametri["d0"]))


def anima(fig, ax, istoric, de_la=0, scara=None):
    # Robotul se misca pe traiectorie, iar sagetile fortelor se recalculeaza la fiecare pas.
    # de_la = pasul de la care porneste animatia (0 = de la START).
    pozitii = istoric["pozitii"]
    f_atractie = istoric["forta_atractie"]
    f_respingere = istoric["forta_respingere"]
    f_total = istoric["forta_totala"]

    # Scara sagetilor: cea mai mare forta din drum are 1.5 unitati pe harta.
    # Aceeasi scara pentru toate trei, ca sa se vada raportul dintre ele.
    # Daca primim scara de la o animatie anterioara, o pastram: asa, cand schimbi xi sau eta,
    # sagetile devin vizibil mai lungi sau mai scurte.
    if scara is None:
        forta_max = max(np.linalg.norm(f, axis=1).max() for f in (f_atractie, f_respingere, f_total))
        scara = 1.5 / forta_max

    # Obiectele care se schimba de la un cadru la altul
    urma, = ax.plot([], [], "k-", lw=3, zorder=4)
    robot, = ax.plot([], [], "o", ms=12, mfc="#1e6fe0", mec="black", zorder=10)
    culori = {"atractie": "#2e7d32", "respingere": "#e8503a", "rezultanta": "#1e6fe0"}
    sageti = {}
    for nume, culoare in culori.items():
        sageti[nume] = ax.annotate("", xy=(0, 0), xytext=(0, 0), zorder=9,
                                   arrowprops=dict(arrowstyle="-|>", color=culoare, lw=2.8,
                                                   shrinkA=0, shrinkB=0, mutation_scale=18))
    text = ax.text(0.98, 0.02, "", transform=ax.transAxes, fontsize=9, ha="right", va="bottom",
                   bbox=dict(fc="white", ec="0.7", alpha=0.9), zorder=11)

    legenda = ax.legend(handles=[Line2D([0], [0], color=c, lw=3, label="Forta " + n) for n, c in culori.items()],
                        loc="upper left", fontsize=9)
    legenda.set_zorder(20)       # legenda ramane deasupra peretilor

    # Pastram pasul la care se afla robotul, ca sa putem continua de acolo
    progres = {"i": de_la, "scara": scara}

    def actualizeaza(i):
        # i = al catelea pas al robotului desenam acum
        progres["i"] = i
        poz = pozitii[i]

        urma.set_data(pozitii[:i + 1, 0], pozitii[:i + 1, 1])
        robot.set_data([poz[0]], [poz[1]])

        for nume, forta in (("atractie", f_atractie[i]), ("respingere", f_respingere[i]),
                            ("rezultanta", f_total[i])):
            sageti[nume].xy = poz + scara * forta            # varful sagetii
            sageti[nume].set_position(poz)                   # baza sagetii (pe robot)
            sageti[nume].set_visible(np.linalg.norm(forta) > 1e-6)

        text.set_text("pas %d\n|F atractie|   = %.2f\n|F respingere| = %.2f\n|F rezultanta| = %.2f" % (
            i, np.linalg.norm(f_atractie[i]), np.linalg.norm(f_respingere[i]), np.linalg.norm(f_total[i])))

    # Cadrele sunt chiar pasii care urmeaza, de la 'de_la' pana la ultimul
    cadre = list(range(de_la, len(pozitii), PASI_PE_CADRU))
    if cadre[-1] != len(pozitii) - 1:
        cadre.append(len(pozitii) - 1)
    animatie = FuncAnimation(fig, actualizeaza, frames=cadre, interval=INTERVAL_MS, repeat=False)
    return animatie, progres


# Tastele care schimba parametrii: tasta -> (parametrul, sens)
ACTIUNI = {
    "up": ("xi", +1), "down": ("xi", -1),       # forta de atractie
    "right": ("d0", +1), "left": ("d0", -1),    # distanta de influenta a respingerii
    "w": ("eta", +1), "s": ("eta", -1),         # forta de respingere
}
AJUTOR = ("\u2191\u2193 atractie (xi)   \u2190\u2192 distanta de influenta (d0)   W/S respingere (eta)   "
          "Shift = pas mare   R = de la start   Spatiu = pauza   3 / 5 / U = harta")


def construieste(nume_harta="3"):
    # Dezactivam scurtaturile matplotlib care s-ar amesteca cu tastele noastre
    for scurtatura in ("keymap.back", "keymap.forward", "keymap.save", "keymap.home"):
        plt.rcParams[scurtatura] = []

    fig, ax = plt.subplots(figsize=(8, 8.5))
    fig.text(0.5, 0.01, AJUTOR, ha="center", fontsize=8)

    # Tot ce se schimba cat timp programul ruleaza
    stare = {"harta": nume_harta, "parametri": dict(PARAMETRI), "grila": None,
             "animatie": None, "progres": None, "istoric": None, "scara": None, "pauza": False}

    def opreste_animatia():
        # La final animatia se opreste singura si isi sterge cronometrul (event_source = None),
        # asa ca verificam inainte sa-l oprim.
        anim = stare["animatie"]
        if anim is not None and anim.event_source is not None:
            anim.event_source.stop()

    def reincarca(de_la_capat):
        # Recalculeaza traiectoria cu parametrii curenti.
        # de_la_capat=False: robotul continua din locul in care se afla acum.
        # de_la_capat=True:  robotul porneste din nou de la START.
        harta = get_map(stare["harta"])
        if stare["grila"] is None:                  # distantele depind doar de harta
            stare["grila"] = grila_distante(harta)

        vechi = stare["istoric"]
        if de_la_capat or vechi is None:
            i = 0
            istoric, status = deplaseaza_robot(harta, **stare["parametri"])
        else:
            i = stare["progres"]["i"]                         # pasul la care e robotul acum
            nou, status = deplaseaza_robot(harta, start=vechi["pozitii"][i], **stare["parametri"])
            # pastram trecutul (pasii de dinainte de i) si lipim viitorul recalculat
            istoric = {cheie: np.concatenate([vechi[cheie][:i], nou[cheie]]) for cheie in nou}
        stare["istoric"] = istoric

        opreste_animatia()                          # oprim animatia veche
        ax.clear()
        deseneaza(ax, harta, stare["parametri"], stare["grila"], istoric, status,
                  traiectorie_completa=False)
        stare["animatie"], stare["progres"] = anima(fig, ax, istoric, de_la=i, scara=stare["scara"])
        stare["scara"] = stare["progres"]["scara"]
        stare["pauza"] = False
        fig.canvas.draw_idle()

    def la_tasta(event):
        if event.key is None:
            return
        tasta = event.key
        # Shift: pentru litere matplotlib da litera mare, pentru sageti "shift+up" etc.
        mare = tasta.startswith("shift+") or (len(tasta) == 1 and tasta.isupper())
        tasta = tasta.replace("shift+", "").lower()

        if tasta in ACTIUNI:
            nume, semn = ACTIUNI[tasta]
            modifica(stare["parametri"], nume, semn, 5 if mare else 1)
            reincarca(de_la_capat=False)             # robotul continua de unde e
        elif tasta == "r":                           # valorile initiale, de la START
            stare["parametri"] = dict(PARAMETRI)
            stare["scara"] = None
            reincarca(de_la_capat=True)
        elif tasta in ("3", "5", "u"):               # alta harta, de la START
            stare["harta"] = tasta.upper()
            stare["grila"] = None
            stare["scara"] = None
            reincarca(de_la_capat=True)
        elif tasta == " ":                           # pauza / continuare
            anim = stare["animatie"]
            if anim.event_source is not None:         # daca animatia s-a terminat, nu e nimic de oprit
                stare["pauza"] = not stare["pauza"]
                if stare["pauza"]:
                    anim.event_source.stop()
                else:
                    anim.event_source.start()

    fig.canvas.mpl_connect("key_press_event", la_tasta)
    reincarca(de_la_capat=True)
    return fig, la_tasta, stare


def main():
    fig, la_tasta, stare = construieste("U")     # pastram variabilele, altfel animatia se opreste
    plt.show()


if __name__ == "__main__":
    main()