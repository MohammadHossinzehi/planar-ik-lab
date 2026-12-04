# planar-ik-lab

Inverse kinematics for planar chains and branching skeletons, in zero dependency JavaScript. Five solvers behind one API, real joint limits, end effector heading targets, a multi effector FABRIK solver for whole skeletons, a seeded benchmark and an interactive canvas demo.

```js
import { Chain, solve } from 'planar-ik-lab';

const arm = new Chain({ lengths: [1, 0.8, 0.6, 0.4], limits: [null, [-2, 2], [-2, 2], [-1, 1]] });
const r = solve(arm, { x: 1.4, y: 1.1, angle: 0.3 }, { solver: 'dls' });

r.converged;   // true
r.angles;      // new relative joint angles (the chain itself is never mutated)
r.positions;   // joint positions from forward kinematics
r.error;       // residual distance to the target
```

## Why this exists

Inverse kinematics is the question "what joint angles put the hand *there*?" It sits under every procedurally animated character foot, robot arm planner and ragdoll grab. The problem is nonlinear, usually redundant (many answers) and sometimes impossible (target out of reach), and the classic algorithms each fail in a different, instructive way:

* **CCD** never makes things worse but curls up from the tip and crawls near the goal.
* **FABRIK** is fast and singularity free but works on positions, so angle limits have to be bolted on.
* **Jacobian transpose** is robust and cheap per step but converges only linearly.
* **Pseudoinverse** methods converge quadratically but blow up when the arm is stretched straight.
* **Damped least squares** fixes that, at the cost of choosing a damping constant.

Most IK code you find online implements one of these, without limits, and is tested by eyeballing an animation. This library implements all of them against one `Chain` model and one result format, so they can be compared honestly, and tests them against closed form answers, finite differences and invariants rather than screenshots.

## Solvers

| name | method | heading targets | notes |
|:--|:--|:--|:--|
| `analytic` | law of cosines | 3 bones via the wrist | exact; returns both elbow branches and picks the one closest to the current pose that satisfies the limits |
| `ccd` | cyclic coordinate descent | via wrist decomposition | each joint takes the nearest allowed rotation, so the error trace is provably monotone |
| `fabrik` | forward and backward reaching | via wrist decomposition | limits enforced in both passes; out of reach targets are solved in one step |
| `jacobian-transpose` | gradient step with Buss's optimal step size | native (weighted third row) | backtracking guarantees the true error never grows |
| `dls` | damped least squares | native | Levenberg Marquardt style adaptive damping plus active set joint limits; the default |

Plus `fabrikTree(skeleton, targets)` for branching skeletons with several end effectors.

### The details that matter

**Adaptive damping.** DLS solves `dθ = Jᵀ (J Jᵀ + λ²I)⁻¹ e`. A fixed λ is either too large (slow, never quite arrives) or too small (wild steps near singularities). Here λ halves after every accepted step and quadruples after a rejected one, so far from the goal it behaves like a careful gradient method and close to it like Gauss Newton, converging quadratically. The benchmark shows the result: a median of 5 iterations, and 10 at the 95th percentile.

**Joint limits as an active set.** Clipping a DLS step to the limits wastes it: the blocked joint's share of the motion simply disappears. Instead, a joint that sits on a limit and is being pushed further out has its Jacobian column zeroed and the step is recomputed, so the remaining joints take up the slack.

**Limits are arcs, not intervals.** Projecting an angle into `[lo, hi]` with a plain clamp is wrong on a circle: for limits `[0.5, 1]` and a requested `-2.9` rad, clamp returns `0.5`, but `1` is closer going round through π. `limitAngle` picks the circularly nearest end, which is what makes CCD's monotonicity guarantee actually hold under limits. There is a brute force test for it.

**Heading targets for positional solvers.** CCD and FABRIK only know about points. If a target carries an `angle`, the wrist is placed one bone length behind the target along that heading, the first n − 1 bones are solved to the wrist, and the last joint is set directly. The same trick turns the two bone closed form into a three bone one.

**Commensurable units.** Orientation error is in radians, position error in length. Both Jacobian methods scale the orientation row by `reach / π` (overridable with `orientationWeight`), and the stall detector and line searches use the same weighted norm. Getting this wrong makes the Jacobian transpose stall completely on heading targets; an early version of this code did exactly that.

**Multi effector FABRIK.** In the backward pass each sub base sits at the centroid of the positions its target carrying branches ask for; the forward pass re-extends every bone from the pinned root, dragging untargeted branches along rigidly. Conflicting targets settle on a symmetric compromise instead of letting one branch win.

## Running it

Requires Node 20 or newer. There are no dependencies to install.

```bash
npm test                # 49 tests, about a second
npm run bench           # solver comparison on 500 seeded reachable targets
npm run demo            # serves the interactive demo at http://localhost:8080/
```

Benchmark flags: `--bones N`, `--trials N`, `--seed N`, `--limits RAD`, `--orientation`, `--restarts N`.

### Benchmark

Six bones, 500 seeded reachable targets, each solve started from a random pose (`node bin/ik-bench.js`):

| solver | success | median iters | p95 iters | ms / solve |
|:--|--:|--:|--:|--:|
| ccd | 99.2% | 6 | 78 | 0.07 |
| fabrik | 99.6% | 3 | 21 | 0.04 |
| jacobian-transpose | 99.6% | 34 | 335 | 0.22 |
| dls | 100.0% | 5 | 10 | 0.04 |

With ±1.5 rad joint limits, a heading constraint and up to five seeded restarts (`--limits 1.5 --orientation --restarts 5`), the problem gets genuinely hard and the methods separate:

| solver | success | median iters | p95 iters | ms / solve |
|:--|--:|--:|--:|--:|
| ccd | 91.0% | 50 | 382 | 0.23 |
| fabrik | 95.6% | 11 | 77 | 0.10 |
| jacobian-transpose | 97.8% | 374 | 1816 | 2.02 |
| dls | 100.0% | 7 | 102 | 0.21 |

Every target is generated by forward kinematics from a pose inside the limits, so it is known to be reachable: a failure means the solver got stuck, not that it was asked the impossible. Timings are from one laptop and are only meaningful relative to each other.

### Demo

`npm run demo` and open the printed URL. Drag to move the target, switch solvers, add joint limits, constrain the heading, or tick *Overlay all iterative solvers* to watch the four methods chase the same target side by side. The *Skeleton* tab drives a two armed figure with multi effector FABRIK. Each solve is warm started from the previous pose, the way a game loop would use it.

## Testing

The tests check behaviour against things that are independently true, not against recorded output:

* **Closed form oracle.** Both analytic branches land on random reachable targets to 1e-12, and unreachable targets produce exactly the least squares residual (distance minus reach when too far, inner radius minus distance when too close).
* **Finite differences.** The analytic Jacobian, including the orientation row, matches central differences at random poses.
* **Convergence rates.** Each iterative solver must reach at least 98% of random reachable targets (97% with headings, 90% under ±2 rad limits), and DLS must use at least 3× fewer iterations than the Jacobian transpose.
* **Invariants.** Results never leave the joint limits; the chain is never mutated; solves are deterministic; CCD's error trace never increases; tree FABRIK preserves every bone length to 1e-9 and never moves the root.
* **Edge cases.** Unreachable targets converge to the distance minus reach optimum for all solvers, DLS stays finite at a fully stretched (rank deficient) configuration, and restarts measurably rescue solvers stuck in local minima under tight limits.
* **Brute force.** `limitAngle` is checked against a dense grid search of the circular distance.

## Layout

```
src/
  chain.js            Chain model: forward kinematics, Jacobian, limits, error
  tree.js             Skeleton and multi effector FABRIK
  vec.js, linalg.js   2D vector helpers and a tiny Gaussian elimination
  random.js           seeded PRNG and random in limit poses
  solvers/
    common.js         shared stopping rules, result shape, wrist decomposition
    analytic.js  ccd.js  fabrik.js  jacobian.js
bin/
  ik-bench.js         benchmark CLI
  serve.js            static server for the demo
demo/index.html       interactive canvas demo
test/                 node:test suites
```

## Limitations

* Planar only. The 3D versions of CCD and DLS are mechanical generalisations; 3D FABRIK limits (cones and twist) are a project of their own.
* Iterative solvers are local. Restarts help, but no method here proves a target unreachable under limits.
* Tree FABRIK does not enforce joint limits.

## References

* Wang and Chen, *A combined optimization method for solving the inverse kinematics problem of mechanical manipulators*, 1991 (CCD).
* Aristidou and Lasenby, *FABRIK: A fast, iterative solver for the Inverse Kinematics problem*, Graphical Models, 2011.
* Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods*, 2004.
* Wampler, *Manipulator inverse kinematic solutions based on vector formulations and damped least squares methods*, 1986.

## License

MIT
