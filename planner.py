# Miscarea robotului pe baza campului potential.
import numpy as np

from fields import forta_atractie, forta_respingere


def deplaseaza_robot(harta, xi, eta, d0, pas=0.05, eps_tinta=0.1, max_pasi=3000, start=None):
    # Misca robotul de la START spre STOP, un pas pe iteratie.
    # Intoarce (istoric, status):
    #   istoric = pozitiile si fortele din fiecare pas
    #   status  = "ajuns", "blocat" sau "max_pasi"

    # daca primim o pozitie de start, plecam de acolo; altfel din START-ul hartii
    if start is None:
        start = harta["start"]
    robot = np.array(start, dtype=float)

    tinta = harta["stop"]
    obstacole = harta["obstacles"]
    xmin, xmax, ymin, ymax = harta["bounds"]

    # listele in care salvam istoricul (pentru desen si animatie)
    pozitii = []
    forte_atractie = []
    forte_respingere = []
    forte_totale = []

    status = "max_pasi"
    fereastra = 60    # cati pasi ne uitam in urma ca sa detectam blocajul

    for _ in range(max_pasi):
        # 1. Fortele din pozitia curenta
        f_atractie = forta_atractie(robot, tinta, xi)
        f_respingere = forta_respingere(robot, obstacole, d0, eta)
        f_total = f_atractie + f_respingere

        # 2. Salvam pozitia si fortele acestui pas
        pozitii.append(robot.copy())
        forte_atractie.append(f_atractie)
        forte_respingere.append(f_respingere)
        forte_totale.append(f_total)

        # 3. Am ajuns la tinta?
        if np.linalg.norm(robot - tinta) < eps_tinta:
            status = "ajuns"
            break

        # 4. Proiectiile rezultantei pe Ox si Oy, si marimea ei
        Fx, Fy = f_total
        marime = np.sqrt(Fx ** 2 + Fy ** 2)

        # 5. Forta zero: atractia si respingerea se anuleaza exact
        if marime < 1e-9:
            status = "blocat"
            break

        # 6. Un pas de lungime 'pas' pe directia rezultantei, pe fiecare axa:
        #    x <- x + pas * Fx / |F|     y <- y + pas * Fy / |F|
        x_nou = robot[0] + pas * Fx / marime
        y_nou = robot[1] + pas * Fy / marime
        robot = np.array([x_nou, y_nou])

        #    NOU: robotul ramane in spatiul de lucru: marginile hartii sunt pereti
        x_nou = min(max(x_nou, xmin), xmax)
        y_nou = min(max(y_nou, ymin), ymax)
        robot = np.array([x_nou, y_nou])

        # 7. Blocaj: dupa 'fereastra' pasi robotul abia s-a deplasat (minim local)
        if len(pozitii) > fereastra:
            if np.linalg.norm(robot - pozitii[-fereastra]) < 3 * pas:
                status = "blocat"
                break

    istoric = {
        "pozitii": np.array(pozitii),
        "forta_atractie": np.array(forte_atractie),
        "forta_respingere": np.array(forte_respingere),
        "forta_totala": np.array(forte_totale),
    }
    return istoric, status