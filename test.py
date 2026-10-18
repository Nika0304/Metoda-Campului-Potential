import numpy as np
from maps import get_map
from fields import forta_atractie, potential_respingere, forta_respingere, forta_totala

m = get_map("3")
tinta = m["stop"]                     # (9, 9)
obstacole = m["obstacles"]

print(forta_atractie(np.array([1.0, 1.0]), tinta, 1.0))        # [8. 8.]

robot = np.array([3.0, 3.5])          # la 0.5 sub latura de jos a triunghiului
print(potential_respingere(robot, obstacole, 1.0, 0.5))        # 0.25
print(forta_respingere(robot, obstacole, 1.0, 0.5))            # [ 0. -2.]
print(forta_totala(robot, obstacole, tinta, 1.0, 0.5, 1.0))    # [6.  3.5]