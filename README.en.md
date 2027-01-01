# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　 | 　[Simulation gallery](#simulation-gallery) · [Quick start](#run-a-simulation) · [Controller](policies/README.md) · [Hardware integration](real/README.md) · [Results](experiment01/REPORT.md)

Can a small biped walk, turn and get back on its feet using C alone? In this project, a coding agent finds failures in simulation, changes the control code and checks the result on fresh virtual robots. The Microduck HD1910 controller runs every 20 ms without a neural network.

**Is it ready to replace the original policy?** No. The code passed **3,072 of 3,072** short walks, but fell **9 times** across seven core tasks that also included long walks and repeated stops. Both configurations of the original policy had **zero falls** in those tasks. We retained the original and published [all nine scenarios and verdicts](experiment01/FAILURES.md). Seven include recorded frame-by-frame poses.

![The same C controller on two virtual robots. One walks ahead while the other reverses and loses balance.](docs/walk.gif)

*The first 4.82 seconds of two simulated 10 m walks at a commanded 0.16 m/s. The x readout measures forward displacement from the start. Left, `r004096` went on to finish 10 m. Right, `r004852` moved forward, reversed and crossed the fall threshold. Both views are [rendered from fresh MuJoCo runs](sim/preview.py).*

## Simulation gallery

These 18 MuJoCo runs use the same C controller, `night01_main`. All use the nominal robot (seed 0) except the right-hand roll, `r023296`. Each tile shows the task name on the left and a measurement from the run on the right. Shorter clips hold their final pose until the group finishes.

### Kicks, ground reach and a short hop

![Left and right kicks above a ground reach and a two-foot hop](docs/sim/skills.gif)

The left and right kicks produced peak horizontal ball speeds of **0.63 and 0.65 m/s**. The beak came within 29.9 mm of the floor in a reach-only test. Both feet left the ground for **60 ms** during the hop. Use the slow-motion command below to inspect the landing.

<details>
<summary><strong>Directional control</strong> · Reverse, sidestep, turn in place and follow an arc</summary>

![Four fixed cameras show a backward walk, a left sidestep, a counterclockwise turn and a left arc](docs/sim/steering.gif)

Each robot starts at rest, follows a command for four seconds, then stops. The top row reports displacement integrated along the body’s forward and left axes during the command. The bottom row reports heading change over the same interval.

</details>

<details>
<summary><strong>Posture control</strong> · Sit and stand, loaded-seat start, crouch and chest motion</summary>

![A complete sit and stand beside a rise from a loaded seat, with crouching and chest motion below](docs/sim/posture.gif)

Top left tests the complete sequence. Top right uses a separate preparation motion to sit. The seat carried load for all 25 frames before the controller took over at frame 151. The bottom row reports crouch depth and pitch range.

</details>

<details>
<summary><strong>Four get-ups</strong> · Prone, supine, left side and right side</summary>

![Four simulated robots changing support and returning to their feet from four lying positions](docs/sim/recovery.gif)

Each run begins on the floor with external clearance and permission to rise. The readouts show peak tilt over the final second. All four passed confirmation, which also checks support on both feet, drift and safety state.

</details>

<details>
<summary><strong>Forward roll</strong> · Two landings with the same controller</summary>

![The nominal robot ends on its back after 271.6 degrees, while the other stands after 360.1 degrees](docs/sim/roll.gif)

The nominal robot on the left rolled 271.6° and ended on its back, missing the rotation and final balance criteria. Archived case `r023296` on the right rotated 360.1° and stood up. One successful example cannot establish a pass rate.

</details>

## Run a simulation

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/). The first run installs locked dependencies and compiles the C controller. The default simulation needs only a CPU. It requires no robot, GPU, model files or other repositories.

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project sim --locked python -m sim --require-pass
```

The command prints JSON. The robot stands for one second, receives a 0.20 m/s command for four seconds and has two seconds to settle. On the reference Windows x64 system, expect `passed: true`, 350 control frames, `results.code.dx` around 0.499 m and `stop` around 0.0128 m.

**Watch a motion.** On a graphical desktop, `--view` replays the simulation you just ran. Close each window before running the next command. Omit `--view` and `--rate` for numerical output alone.

```sh
uv run --project sim --locked python -m sim --task pivot --view
uv run --project sim --locked python -m sim --task kick_left --view --rate 0.5
uv run --project sim --locked python -m sim --task rise_front --view
uv run --project sim --locked python -m sim --task hop_stable --view --rate 0.25
```

**Reproduce the two walks at the top of this page.** Both commands should exit successfully on the reference platform. The left case returns `passed: true`. The right returns `passed: false` with `fall` in `results.code.hard`. The `--require-exact` flag checks the trajectory digest and verdict against the archive. Use `--require-pass` to require a successful motion.

```sh
uv run --project sim --locked python -m sim --case r004096 --require-exact
uv run --project sim --locked python -m sim --case r004852 --require-exact
```

<details>
<summary>More commands · 31 tasks, offline gallery, video export and batch checks</summary>

Run from the repository root. Video output requires OpenGL and a new file path. The gallery includes 13 nominal demonstrations and a second roll for comparison. Open the generated `index.html` locally. `sim.montage` renders the five groups above and `sim.preview` renders the opening pair of walks. Both verify trajectory digests and verdicts for the archived cases they use. See the [rendering notes](sim/ACTIONS.md#重建首页动图) and [simulator options](sim/README.md). If an archived trajectory differs locally, use `--case r004852 --view` to inspect your local run.

```sh
uv run --project sim --locked python -m sim --list
uv run --project sim --locked python -m sim --task long --speed 0.16 --seed 73 --family 3
uv run --project sim --locked --extra video python -m sim.gallery
uv run --project sim --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
uv run --project sim --locked --extra video python -m sim.montage runs/panels
uv run --project sim --locked --extra video python -m sim.preview walk.gif
```

These commands check 11 locomotion cases, 148 action and recovery cases, and all 19,456 action and recovery cases, respectively. The default action sample is 24 cases. Each action check also runs 13 nominal preflights. The full check takes substantially longer.

```sh
uv run --project sim --locked python -m sim.check --extended --exact
uv run --project sim --locked python -m sim.action_check --extended --exact
uv run --project sim --locked python -m sim.action_check --all --exact
```

The reference platform is Windows x64, CPython 3.12.9 and MuJoCo 4.2.0. All 11 locomotion trajectories and verdicts matched there, including two falls. The [previous full check](sim/ACTIONS.md) also matched the original 9,216 skill and 10,240 recovery cases, including failures. WSL Ubuntu 24.04 matched 9/11 locomotion verdicts and 0/11 trajectory digests. Neither fall reproduced there. For cross-platform comparisons, inspect `same_trajectory` and `same_verdict` in `results.code.reference`.

**Optional ONNX comparison.** Only the [velstand digest](assets.lock.json) is included. With an authorized model, `--model` verifies its digest before running both original configurations separately. This option works for locomotion without a viewer or video output.

```sh
uv run --project sim --locked --extra baseline python -m sim --case r000000 --model /path/to/policy.onnx
```

</details>

## How the controller works

The [C walking controller](policies/night01_main/controller.c) runs at 50 Hz. Its 61 inputs include gravity direction, angular velocity, joint angles and velocities, the previous action and current commands. It estimates how the body is tipping, manages starts, turns and stops, and outputs 14 raw actions relative to HOME. The [execution layer](experiment01/engine.c#L105-L145) applies scaling, filtering and joint limits. The controller has no access to simulator contact states or injected delays.

Consider a stop request that arrives mid-stride. In [development failures](experiment01/SEVEN.md), some robots had both feet on the ground while the torso rocked further with each swing. We used angular velocity to [predict posture](policies/night01_main/controller.c#L653-L681) a few milliseconds ahead and compared this with extending the step.

Each variant faced [4,608 starts and stops](experiment01/PROGRESS.md#1-月-1-日-0239) on the same 512 virtual robots. A 15 ms prediction reduced falls from 48 to 27 and increased passes from 4,412 to 4,466. Extending the step gave just 24 falls, but missed the braking criterion 355 times. A good stop must keep the robot upright and within the allowed distance. These were development comparisons. Only the frozen controller counts toward the official result.

Our approach to heuristic learning draws on Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/). Our long-term goal is **0 NN, 0 RL** across design, parameter generation and selection. Round 1 runs entirely in code. During development we fitted feedback for walking, sitting and standing, and rolling from ONNX demonstrations. Both kicks reused teacher-derived balance feedback. The full development history has yet to receive a separate 0 RL audit. [Policy provenance](docs/POLICY_PROVENANCE.md) · [Research principles](docs/PRINCIPLES.md)

## Round 1 blind evaluation

The [12-hour challenge](docs/night-01.md) froze one candidate, `night01_main`. The official V1 evaluation covered 95 groups, 37,376 scenarios and 89,600 policy runs including comparisons. These seven core tasks used 1,024 runs per policy per row with matched robots and conditions. Early terminations count in the denominator.

| Task | Code passes | Code falls | ONNX export passes | ONNX execution passes |
|---|---:|---:|---:|---:|
| Short 0.12 m/s (supplementary) | 1,024 | 0 | 217 | 327 |
| Short 0.16 m/s | 1,024 | 0 | 118 | 454 |
| Short 0.20 m/s | 1,024 | 0 | 36 | 274 |
| Disturbed stance, 600 s | 819 | 0 | 24 | 35 |
| 10 m at 0.16 m/s | 848 | 2 | 0 | 0 |
| 10 m at 0.20 m/s | 891 | 2 | 0 | 0 |
| 50 start–stop cycles | 304 | 5 | 0 | 2 |

**Reading the table.** Both ONNX columns simulate the same velstand at scale 1, with head/leg filters of 1/1 for export and 0.5/0.7 for execution. Out-of-range requests, insufficient travel, heading errors or poor stops can fail a run even when the robot stays upright. Neither original configuration passed a 10 m trial. Export fell short of the distance in 984 and 1,007 runs at the two speeds. [Failure counts and confidence intervals](experiment01/evidence/official01_walk.md)

Each main speed and endurance task requires ≥99% overall, ≥98% in every condition family and zero hard failures. **Both main short walks passed. All four endurance tasks fell short.**

- **Walking.** Short walks require effective foot alternation, direction control, a stable stop and at least 40% of integrated commanded travel. At 0.20 m/s, median speed over four seconds including startup was 0.126 m/s. The official 10 m peak lateral limit is 50 cm. At the advanced 30 cm limit, 597 and 646 runs passed in speed order.
- **Stance and stopping.** No falls occurred in stance, but 203 trials exceeded cumulative slip limits. In 719 repeated-stop trials, the within-trial 95th percentile stopping distance exceeded 30 mm. Of [nine falls in 7,168 runs](experiment01/FAILURES.md), eight showed instability during stopping. The ninth is the startup failure on the right above.
- **Directions and skills.** Eight of 14 directional tasks met their targets. Get-ups from four lying orientations succeeded in 3,048 of 3,072 trials with external permission and clearance. Of eight other skills, `crouch` and `idle_chest` met their own criteria. Neither had a matched original baseline. `ground_pick` tested reach only. Grasping remains unverified. [Action guide](sim/ACTIONS.md)

[V2](experiment01/V2_COMPARISON.md) explored scoring sensitivity on the same data. The official V1 scores stand. [Post-blind variant 8](experiment01/RESCUE.md) fell 57 times on 192 new robots versus 52 for the frozen version. We rejected it.

## From simulation to hardware

Simulation captures some failure modes. We still lack a success rate for this robot. [Transfer tests](experiment01/TRANSFER.md) varied mass distribution, centers of mass, mounting offsets, servo asymmetry, voltage, thermal derating, floors and delays. Some ranges were exploratory and still need [physical calibration](docs/sim2real.md).

| Directory | Purpose |
|---|---|
| [sim/](sim/README.md) | Standalone simulation, replay and verification. Replace `repro` with `sim` in both the project path and the Python module name |
| [policies/](policies/README.md) | C source, constants and manifest shared by simulation and hardware integration. Verify the frozen copy with `python -I -S policies/verify.py` |
| [real/](real/README.md) | control.69 adapter and q01–q08 history. q08 passed eight simulated bus tests on a Linux host. Default builds refuse real hardware |
| [experiment01/](experiment01/REPORT.md) | Round 1 research, frozen candidate, original scoring and failure records. The original ID `night01_main` is retained |

[Earlier hardware observations](experiment01/P0.md) involved a different controller. The history in `real/` identifies source revisions. It cannot establish the active version on a device. Mock tests leave real loads and the Bluetooth link unverified. Round 1 establishes no hardware success rate for the frozen release.

## Audit and license

- [Round 1 scope](CHALLENGE.current.md) · [Research plan](docs/plan.md) · [Scoring](docs/acceptance.current.md) · [LLM use](docs/LLM_USAGE.md)
- [Early experiments](docs/references.md#m0-开发记录) · [Development controller](docs/controller.md) · [Progress](experiment01/PROGRESS.md) · [Milestones](experiment01/MILESTONES.md) · [Registry](experiment01/EXPERIMENT_REGISTRY.csv) · [Iteration log](experiment01/OPTIMIZATION_LOG.md) · [Lineage](experiment01/CONTROLLER_EVOLUTION.md) · [Offline viewer](experiment01/REVIEW.html)
- The [original brief](CHALLENGE.md) and [original criteria](docs/acceptance.md) retain their frozen wording. Branch `experiment/night01`, candidate `331cdb0`, [freeze](experiment01/FROZEN.json) tag `night01/frozen` (`04378a3`), official results `fd575d4`. For the shallow clone above, run `git fetch --unshallow --tags` before the [historical audit](experiment01/REPRODUCE.md). Git contains selected replays and summaries. Some large files remain local.
- Original contributions use [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license that excludes specified parties. Third-party code and robot geometry have separate terms. See [NOTICE](NOTICE) and [references](docs/references.md).
