# Rigid Body Physics

A 2D physics engine written from scratch in plain JavaScript, with no dependencies and no build
step. Boxes stack, balls bounce, bridges sag and pendulums swing, and you can grab anything with
the mouse. Every behaviour is checked against the physics it is supposed to obey: conservation
laws, textbook formulas and brute-force geometry.

## Try it

```bash
git clone https://github.com/CadenAP210/rigid_body_physics.git
cd rigid_body_physics
python3 -m http.server 8000     # any static file server works
```

Then open http://localhost:8000. The demo has five scenes: a 210-box pyramid, a rope bridge with
shapes dropped on it, 150 shapes raining into a bin, a Newton's cradle and a tower. Drag any
object with the mouse.

`npm test` runs the 11 tests (about 3 seconds) and `npm run experiments` reproduces every number
below (about a minute). Both need Node 18 or newer.

## How it works

| File | Contents |
|---|---|
| `src/body.js` | Circles and convex polygons; area, centroid and moment of inertia computed from the vertices |
| `src/collide.js` | Contact manifolds: circle–circle, polygon–circle, and polygon–polygon by the separating axis theorem with reference-face clipping |
| `src/world.js` | Sweep-and-prune broad phase; contact constraints with friction and restitution; the time step |
| `src/joints.js` | Revolute (hinge), distance (rod) and mouse joints |
| `src/scenes.js` | The demo and test scenes |

Each step applies gravity, finds touching pairs, then solves every contact and joint with
**sequential impulses** (Catto, 2005): it fixes one constraint at a time and sweeps over all of
them several times. Impulses are clamped on their running total for the step, not on each
correction, so a contact can push but never pull and friction stays within μ times the normal
force. The totals are remembered between steps and applied up front next time (**warm
starting**), which is what lets tall stacks settle. A small allowed overlap (5 mm) and a gentle
positional correction keep resting contacts from jittering.

## Results

### Conservation and textbook physics

| Check | Engine | Exact |
|---|---|---|
| 40 bodies colliding for 10 s with no gravity: change in total momentum | < 1e-9 | 0 |
| Same, change in angular momentum | < 1e-8 | 0 |
| Equal discs, perfectly elastic head-on collision | velocities swap, energy kept to 1e-6 | swap |
| Rebound height / drop height, e = 0.4 | 0.158 | e² = 0.160 |
| Same, e = 0.8 | 0.641 | 0.640 |
| Box on a 25° slope, μ = 0.4: acceleration | 0.5895 m/s² | g (sin θ − μ cos θ) = 0.5895 |
| Box on a 15° slope, μ = 0.4 (below the friction angle) | stays put | stays put |
| Newton's cradle, 5 balls: speeds just after impact | 0, 0, 0, 0, 3.70 m/s | 0, 0, 0, 0, 3.72 |

Momentum is conserved to rounding error because every impulse is applied to both bodies in equal
and opposite amounts at the same point. The cradle works because the balls hang with 1 mm gaps,
so the impacts happen one after another, as they do in a real cradle.

### A pendulum against the exact solution

A disc on a 2 m hinge released from 60°. The exact period of a large swing involves an elliptic
integral: T = 4 √(I/(m g d)) K(sin(θ₀/2)) = 3.04653 s.

| Steps per second | Period | Error | Energy change after 30 s |
|---|---|---|---|
| 60 | 3.04221 s | −0.14% | −6.5% |
| 120 | 3.04658 s | +0.002% | −0.4% |
| 240 | 3.04671 s | +0.006% | +0.25% |
| 480 | 3.04660 s | +0.002% | +0.19% |
| 1920 | 3.04653 s | +0.0002% | +0.05% |

At the default 60 Hz the hinge's positional correction drains some energy. Faster steps track the
exact answer closely.

### Stacking: why warm starting matters

Each scene runs for 10 s at 60 steps per second. It counts as standing if no box moved more than
0.5 m.

| Scene | Solver iterations | With warm starting | Without |
|---|---|---|---|
| Tower of 10 boxes | 4 | collapsed | collapsed |
| | 8 | standing (2 cm drift) | collapsed |
| | 16 | standing (1 cm) | collapsed |
| | 32 | standing (6 mm) | standing (15 cm) |
| Pyramid of 210 boxes | 4 | standing (27 cm) | collapsed |
| | 8 | standing (5 cm) | collapsed |
| | 16 | standing (2 cm) | collapsed |
| | 32 | standing (1 cm) | collapsed |

Without warm starting, each step has to rebuild the force holding up the stack from nothing, and
a few iterations can't push it through 20 layers of boxes. With it, the 210-box pyramid stands
on as few as 4 iterations and comes fully to rest (kinetic energy 2e-8 J after 10 s at 8
iterations).

### Speed

Shapes piled in a bin, 10 iterations per step, on one core in Node:

| Bodies | Time per step | Pairs tested by the broad phase | All pairs |
|---|---|---|---|
| 103 | 0.39 ms | 230 | 5,253 |
| 203 | 1.03 ms | 488 | 20,503 |
| 403 | 2.30 ms | 1,017 | 81,003 |
| 803 | 4.56 ms | 1,666 | 322,003 |

Sweep and prune keeps the work roughly proportional to the number of bodies: 800 bodies run
comfortably faster than real time at 60 Hz.

## Tests

The tests check mass properties against the formulas for boxes, discs and hexagons. They compare
the collision code with a brute-force separating-axis test on 2,000 random shape pairs, and the
broad phase with an all-pairs check. They also cover conservation of momentum and angular
momentum, the elastic collision, the bounce height, friction on a slope, the pendulum period and
a stable pyramid.

## License

MIT. See [LICENSE](LICENSE).
