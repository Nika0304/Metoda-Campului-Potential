"""Potentiale si forte din metoda campului potential (cap. 7.9)."""
import numpy as np

from geometry import closest_on_polygon


# Atractia (spre tinta)

def potential_atractie(robot, tinta, xi):
    #U_a = 1/2 * xi * d_final^2   (formula 7.9)
    distanta_tinta = np.linalg.norm(robot - tinta)
    return 0.5 * xi * distanta_tinta ** 2


def forta_atractie(robot, tinta, xi):
    #F_a = -xi * (C - C_final)   (formula 7.10), vector [Fx, Fy]
    return -xi * (robot - tinta)


#  Respingerea (dinspre obstacole)
def potential_respingere(robot, obstacole, d0, eta):
    #U_r = 1/2 * eta * (1/d - 1/d0)^2 daca d <= d0, altfel 0   (formula 7.13)
    #Potentialele obstacolelor se aduna (7.16).

    potential = 0.0
    for poligon in obstacole:
        _, distanta = closest_on_polygon(robot, poligon)
        # obstacolul conteaza doar in raza lui de influenta d0
        if distanta < d0:
            potential += 0.5 * eta * (1 / distanta - 1 / d0) ** 2
    return potential


def forta_respingere(robot, obstacole, d0, eta):
    #F_r = eta * (1/d - 1/d0) * 1/d^2 * grad(d)   (formula 7.14)
    #Fortele obstacolelor se aduna vectorial (7.18). Intoarce [Fx, Fy].

    forta = np.zeros(2)
    for poligon in obstacole:
        punct, distanta = closest_on_polygon(robot, poligon)
        if 0 < distanta < d0:
            # grad(d): versorul dinspre obstacol spre robot
            gradient_d = (robot - punct) / distanta
            marime = eta * (1 / distanta - 1 / d0) / distanta ** 2
            forta += marime * gradient_d
    return forta


#  Rezultanta
def forta_totala(robot, obstacole, tinta, xi, eta, d0):
    #F = F_a + F_r   (formula 7.6)
    return forta_atractie(robot, tinta, xi) + forta_respingere(robot, obstacole, d0, eta)