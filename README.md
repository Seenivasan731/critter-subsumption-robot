# Critter: a 10-behaviour subsumption robot in Webots

![Webots](https://img.shields.io/badge/Webots-R2023b-red)
![Python](https://img.shields.io/badge/Python-3.x-blue)
![Robot](https://img.shields.io/badge/Robot-e--puck-green)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

An autonomous e-puck robot that looks after itself in a simulated world: it finds food and water, sleeps, avoids obstacles, patrols, photographs objects, goes home at night and escapes a predator. The controller uses **Brooks' subsumption architecture**. There is no central planner, and each behaviour is a layer that can suppress the layers below it.

## Highlights

- **10 behaviours in 10 layers**, arbitrated by fixed priority and suppression
- **Internal drives** (hunger, thirst, tiredness) with hysteresis: a need switches on at its threshold and off only when it reaches 0
- **Sensor-driven**: 8 IR proximity sensors, light sensors for day and night, a front camera for colour-blob detection and a floor camera for terrain
- **Day/night cycle** with a nocturnal homing routine
- **Latching and debouncing** so behaviours do not flicker between states
- **Repeatable runs** using a fixed random seed

## Architecture

| Layer | Behaviour | Trigger |
|:-:|---|---|
| **L9** | Flee predator | Cat close in camera view; latched until 2.5 s after it leaves view |
| **L8** | Dizzy | A flee has just ended; wobbles for 4 s |
| **L7** | Nocturnal homing | Dark for 3 s; returns to the bed and waits |
| **L6** | Curiosity photographer | A duck or ball is in view and not photographed recently |
| **L5** | Patrol checkpoints | Daytime, no needs, not on a break; visits three cones |
| **L4** | Avoid obstacles | Front IR above threshold |
| **L3** | Sleep | Tiredness ≥ 80 |
| **L2** | Search water + drink | Thirst ≥ 70 |
| **L1** | Search food + eat | Hunger ≥ 70 |
| **L0** | Wander | Default when nothing else is active |

Higher layers suppress lower ones. For example, Flee interrupts eating, and Homing interrupts a patrol at nightfall.

```mermaid
flowchart TB
    S[Sensors<br/>IR, light, cameras] --> L9
    S --> L0
    subgraph HIGH[High-priority level]
    direction LR
    L9[L9 Flee predator] --- L8[L8 Dizzy] --- L7[L7 Nocturnal homing] --- L6[L6 Curiosity photographer] --- L5[L5 Patrol checkpoints]
    end
    subgraph LOW[Low-priority level]
    direction LR
    L4[L4 Avoid obstacles] --- L3[L3 Sleep] --- L2[L2 Search water + drink] --- L1[L1 Search food + eat] --- L0[L0 Wander]
    end
    HIGH -- suppresses --> LOW
    HIGH --> M[Motors + LEDs]
    LOW --> M
```

## Getting started

**Requirements:** [Webots R2023b](https://cyberbotics.com/) and Python 3.

```bash
git clone https://github.com/Seenivasan731/critter-subsumption-robot.git
```

1. Open `worlds/critter_arena.wbt` in Webots.
2. Press **Play**.
3. The on-screen overlay shows the active layer, the robot's drives and its "thoughts". The console logs every behaviour change.

**Tip:** do not save the world while the simulation is running, because Webots would store the moved objects as new start positions.

### Options

| Environment variable | Default | Purpose |
|---|---|---|
| `CRITTER_SEED` | `2` | Random seed; change it for a different run |

## Project structure

```
critter-subsumption-robot/
├── controllers/critter/critter.py   # subsumption controller (all 10 layers)
├── worlds/critter_arena.wbt         # arena: pond, grass, rocks, cones, ducks, ball, cat
└── worlds/textures/floor2.jpg       # floor texture
```

## What I learned

- Simple, well-ordered layers can produce lifelike behaviour without any central planning.
- Hysteresis and latching are essential, because without them the robot switches back and forth between behaviours.
- Fixed priorities are predictable but not always sensible: a starving robot still sleeps first. A natural next step is **urgency-based arbitration**, where a critical need can override a higher layer.

## Acknowledgements

Built for the Behavioural Robotics module, BEng (Hons) Robotics and Artificial Intelligence, University of Hertfordshire (delivered at PSB Academy).

Reference: R. A. Brooks, "A robust layered control system for a mobile robot," *IEEE Journal of Robotics and Automation*, vol. 2, no. 1, pp. 14–23, 1986.

## License

[MIT](LICENSE) © 2026 Muthu Kirushnan Seenivasan
