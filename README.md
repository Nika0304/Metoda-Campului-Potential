# Artificial Potential Field – Robot Path Planning

An interactive 2D simulation of a point robot that finds its way from **START** to **STOP** through polygonal obstacles, using the **Artificial Potential Field (APF)** method. It is written in Python, with NumPy for the math and Matplotlib for the visuals and animation.

The target pulls the robot toward it, and the obstacles push it away. At every step the robot moves along the resultant force. APF has a well-known weakness: the robot can get stuck in a local minimum, for example inside a U-shaped obstacle. When that happens, a **lateral (tangential) force** turns on by itself and steers the robot around the obstacle.

## Features

- **Attractive and repulsive forces**, both linear in distance
- **Automatic local-minimum escape** using a lateral force tangent to nearby obstacles
- **Smart side selection**: the planner simulates going around both the left and the right side, then picks the shorter path that reaches the target. You can also force a side
- **Live animation**: the robot moves step by step, with arrows for the attractive, repulsive, lateral and resultant forces, all drawn at the same scale
- **Field visualization**: repulsive iso-distance lines around obstacles (at d₀/3, 2·d₀/3 and d₀) and attractive circles around the target
- **Real-time parameter tuning** from the keyboard. The robot continues from its current position, so you see the effect right away
- **Interactive map editing**: draw new obstacles, delete them, and move START and STOP with the mouse
- **Three built-in maps**: 3 obstacles, 5 obstacles, and a U-shaped trap
- **Safety handling**: collision detection, workspace walls, and adaptive repulsion very close to obstacles

## The Method

Notation: **q** is the robot position, **q_goal** is the target, **d** is the distance to the closest point of an obstacle, and **d₀** is the obstacle's radius of influence.

| Component | Potential | Force |
|---|---|---|
| Attractive | U_a = ½ · ξ · ‖q − q_goal‖² | F_a = −ξ · (q − q_goal) |
| Repulsive (only if d < d₀) | U_r = ½ · η · (d₀ − d)² | F_r = η · (d₀ − d) · n̂ |
| Lateral (only when stuck) | – | tangent to nearby obstacle edges, scaled by `lat` |

Here n̂ is the unit vector pointing from the obstacle toward the robot. The forces from all obstacles add up as vectors:

```
F_total = F_a + Σ F_r + F_lat
```

At every iteration the robot takes a fixed-length step along the resultant, using its projections on the x and y axes:

```
x ← x + step · Fx / |F|
y ← y + step · Fy / |F|
```

When the robot gets very close to an obstacle (d < d₀/6), η is temporarily increased. This keeps the repulsion at least twice as strong as the attraction, so the robot does not enter the obstacle.

### Local-minimum escape

1. **Detection.** The robot is considered stuck if it has barely moved over the last 60 steps, or if the resultant force is exactly zero.
2. **Activation.** The lateral force turns on. It is tangent to the obstacles closest to the robot and acts within a radius of 2·d₀. Its strength is `lat` × the attractive force, so `lat > 2` overcomes the attraction.
3. **Side choice.** The side (left or right) is chosen automatically. The planner simulates both and keeps the shorter path that succeeds. Press `P` to force a side.
4. **Deactivation.** The lateral force turns off once the robot is clearly closer to the target than it was where it got stuck (by at least 1 unit). From there, the attraction alone can bring it to STOP.

With the default parameters (ξ = 1, η = 10, d₀ = 1):

| Map | Without lateral force (`lat = 0`) | With lateral force (`lat = 4`) |
|---|---|---|
| 3 obstacles | reaches target | reaches target |
| 5 obstacles | reaches target | reaches target |
| U | **stuck in local minimum** | reaches target |

### Possible outcomes

| Status (in code) | Meaning |
|---|---|
| `ajuns` | Reached the target |
| `aproape` | Stopped near the target. The target is within d₀ of an obstacle, so try a smaller d₀ |
| `blocat` | Stuck in a local minimum, even with the lateral force |
| `coliziune` | Hit an obstacle because attraction beat repulsion. Increase η or d₀, or decrease ξ |
| `max_pasi` | Reached the maximum number of steps |

## Project Structure

```
Metoda-Campului-Potential/
├── viz.py          # Main entry point: interactive visualization, animation, keyboard/mouse controls
├── planner.py      # Robot motion loop, local-minimum detection, lateral-force logic, collision checks
├── fields.py       # Attractive, repulsive and lateral potentials and forces
├── geometry.py     # Closest point / distance from a point to a segment and to a polygon
├── maps.py         # Built-in maps (3 obstacles, 5 obstacles, U-shape) + quick map preview
├── parameters.py   # Default parameters, their limits and keyboard increments
└── test.py         # Quick headless run on all maps (prints the final status)
```

> **Note:** the comments and identifiers in the code are in Romanian. For example, `forta_atractie` means attractive force, `harta` means map, and `tinta` means target.

## Getting Started

### Requirements

- Python 3.8+
- NumPy
- Matplotlib

```bash
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install numpy matplotlib
```

### Run

```bash
python viz.py      # interactive simulation (starts on the U-shaped map)
python maps.py     # preview the three built-in maps side by side
python test.py     # headless run on all maps, prints the status of each
```

## Controls

### Keyboard

| Key | Action |
|---|---|
| `↑` / `↓` | Increase / decrease attraction ξ (`xi`) |
| `→` / `←` | Increase / decrease influence distance d₀ (`d0`) |
| `W` / `S` | Increase / decrease repulsion η (`eta`) |
| `D` / `A` | Increase / decrease lateral-force strength (`lat`) |
| `P` | Cycle the side the robot goes around on: auto → left → right |
| `Shift` + key | Bigger step (×5) |
| `R` | Reset the parameters and restart from START |
| `Space` | Pause / resume |
| `3` / `5` / `U` | Switch map |
| `C` | Reload the original map (removes drawn obstacles) |
| `Z` | Undo the last obstacle |

### Mouse

| Action | How |
|---|---|
| Draw an obstacle | Press `O`, then click to add vertices. Press `Enter` or right-click to close the polygon, `Backspace` to remove the last vertex, and `Esc` to finish |
| Delete an obstacle | Right-click on it |
| Move START | Press `I`, then click (the simulation restarts) |
| Move STOP | Press `F`, then click (the robot heads to the new target) |

## Parameters

Defaults are set in [`parameters.py`](parameters.py):

| Parameter | Default | Range | Description |
|---|---|---|---|
| `xi` | 1.0 | 0.1 – 5.0 | Attractive force gain |
| `eta` | 10.0 | 1.0 – 50.0 | Repulsive force gain |
| `d0` | 1.0 | 0.2 – 3.0 | Obstacle radius of influence |
| `lat` | 4.0 | 0.0 – 10.0 | Lateral force as a multiple of the attraction (0 = off) |
| `parte` | 0 | −1 / 0 / +1 | Side to go around on: left / auto / right |
| `pas` | 0.05 | – | Robot step length |

## Built-in Maps

| Map | Description |
|---|---|
| `3` | A triangle, a quadrilateral and a rectangle between START (1, 1) and STOP (9, 9) |
| `5` | Five obstacles of different shapes, forming a denser environment |
| `U` | A U-shaped trap that opens toward START, the classic local-minimum case |

The workspace is a 10 × 10 square, and its edges act as walls.

## Assumptions

- The robot is a point.
- Obstacles are already expanded, so no Minkowski sum is computed.
- A collision means the next step would land inside an obstacle or on its edge. The robot then stays at its last valid position.

## Authors

- Tănase Alexandra
- Tîrsîna Nicoleta

Politehnica University of Timișoara, Faculty of Automation and Computer Engineering
