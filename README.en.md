# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　 | 　[Simulation gallery](#simulation-gallery) · [Quick start](#run-a-simulation) · [How it works](#how-the-controller-works) · [Blind evaluation](#round-1-blind-evaluation) · [Hardware progress](#hardware-progress)

Microduck-HL grew out of Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/) ([中文](https://trinkle23897.github.io/beating-neural-nets/#zh)). We applied the article’s idea of heuristic learning to a biped, letting an AI coding agent rewrite the motion policy in response to simulation feedback. **Could a pure C controller match or beat Microduck’s original reinforcement learning policy on walking stability?**

We gave the agent [12 hours](docs/night-01.md) to study how an 820 g Microduck HD1910 takes a step, turns and stops in MuJoCo. It revised the controller autonomously and tested its changes on fresh virtual robots. The resulting policy computes an action every 20 ms using [C code](policies/night01_main/controller.c) and a [table of constants](policies/README.md). **It runs without neural networks, ONNX Runtime or cloud services.**

## G37 + RR01 · Current research mainline

[Pure C controller](v2/g37/original/merged.c) · [Frozen parameters](v2/g37/original/lock.json) · [Integration report](v2/g37/README.md) · [Paired results](v2/g37/original/comparison.csv)

G37 handles walking and balance recovery. RR01 assists when a sustained, light reverse command fails to move the robot backward. The combined controller runs at 50 Hz and keeps q09 sit-to-stand. In **10,552 matched simulation cases** on 320 virtual robots, it reduced falls by **37.6%** relative to q09 and preserved all **2,462** previously passing wood-floor trajectories.

| Controller | Falls | Full passes | New falls vs. q09 |
|---|---:|---:|---:|
| q09 | 420 | 6,513 | — |
| G37 | 262 | 6,599 | 2 |
| **G37 + RR01** | **262** | **6,623** | **2** |

RR01 added **24 full passes** over G37, including 14 in reverse, 4 under stress and 6 during transitions back to forward walking. It introduced no new falls or hard failures. Assistance starts after about 2.6 seconds, too late to address falls on the first two steps.

**Deployment status.** Against q09, the combined controller still had two new falls on 10 m mat walks and two new slip violations. [All four replays](v2/g37/original/replays.csv) matched G37 with RR01 inactive. The combined controller has not cleared hardware acceptance. The robot and gamepad mapping remain unchanged.

We retained G37 after a [separate blind evaluation](v2/g37/BLIND.md) on 6,992 cases. G37 fell 203 times, the revised guard 209 times and the P37 backup 280 times. See also the [three-hour challenge](v2/REPORT.md), [interactive comparison](v2/dashboard/index.html), [fall-prevention study](v2/rescue/OVERVIEW.md) and [reverse experiments](rr/README.md).

### First-round highlights and hardware trials

These highlights from the [first blind simulation evaluation](experiment01/REPORT.md) all come from one frozen controller, `night01_main`.

| Task | Result | What we tested |
|---|---:|---|
| Short walks | **3,072 / 3,072** | Starts, foot alternation, direction and stopping across three commanded speeds, 1,024 runs each |
| Get-ups from four orientations | **3,048 / 3,072** | With external clearance and permission, the robot recovered in 99.22% of runs from its front, back or either side |
| Crouch and chest motion | **768 / 768 each** | Depth and hold time for the crouch, pitch range and cycles for chest motion, and balance for both |

**Hardware progress.** [q08](real/Q08.md) completed a gamepad walking trial on one HD1910. [q09](real/Q09.md) adds eight gamepad actions. The operator subsequently [reported](terrain/FIELD.md) steady forward walking on wood, frequent falls on a cushioned mat and instability when getting up from sitting or starting to reverse on wood. [Separate paired simulations](terrain/README.md) examine these observations and forward jump distance. The field controller, original blind results and button mapping remain unchanged.

## Simulation gallery

![Four fixed cameras show a backward walk, a left sidestep, a counterclockwise turn and a left arc](docs/sim/steering.gif)

*The top row shows a backward walk and a left sidestep. The bottom row shows a left turn in place and a left arc. Each fixed camera shows a four-second command and the stop that follows. The readouts show displacement along the robot’s own axes or heading change during the command.*

All 16 demonstrations in this section use the nominal robot (seed 0). Each tile shows an independent simulation, with the task name on the left and a measurement on the right. Shorter clips hold their final pose until the group finishes.

<details>
<summary><strong>Four get-ups</strong> · Prone, supine, left side and right side</summary>

![Four simulated robots changing support and returning to their feet from four lying positions](docs/sim/recovery.gif)

The robot starts on the floor and has 10 seconds to recover. Throughout the final second it must stand on both feet without other support, stay below 8° of tilt and drift less than 15 mm horizontally. The readouts show peak tilt during that second.

</details>

<details>
<summary><strong>Kicks, ground reach and a short hop</strong> · Ball contact, takeoff and landing</summary>

![Left and right kicks above a ground reach and a two-foot hop](docs/sim/skills.gif)

Peak horizontal ball speed reached **0.63 m/s on the left kick and 0.65 m/s on the right**. The beak came within 29.9 mm of the floor in the reach test. Both feet left the ground for **60 ms** in the hop. Try the slow-motion command below to inspect the landing.

</details>

<details>
<summary><strong>Posture control</strong> · Sit and stand, rise from a loaded seat, crouch and chest motion</summary>

![A complete sit and stand beside a rise from a loaded seat, with crouching and chest motion below](docs/sim/posture.gif)

Top left shows the full sit-and-stand sequence. Top right uses a separate motion to prepare a seated posture. The seat carried load for all 25 frames before the controller took over at frame 151. The bottom row reports crouch depth and pitch range.

</details>

## Run a simulation

The quick start runs the frozen `night01_main` demo. To verify the G37 + RR01 records, run `python -B -m v2.g37.ledger` from a full Git checkout with tags.

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/). The first run installs locked dependencies and compiles the C controller. The default simulation needs only a CPU. No robot, GPU or model files are required.

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project sim --locked python -m sim --require-pass
```

The command prints JSON. The robot stands for one second, receives a 0.20 m/s command for four seconds and has two seconds to settle. On the reference Windows x64 system, expect `passed: true` and 350 frames. Forward travel (`results.code.dx`) is about 0.499 m and stopping distance (`results.code.stop`) about 0.0128 m.

**Watch a motion.** On a graphical desktop, `--view` replays the simulation you just ran. Close each window before running the next command. Omit `--view` and `--rate` for numerical output alone.

```sh
uv run --project sim --locked python -m sim --task pivot --view
uv run --project sim --locked python -m sim --task kick_left --view --rate 0.5
uv run --project sim --locked python -m sim --task rise_front --view
uv run --project sim --locked python -m sim --task hop_stable --view --rate 0.25
```

<details>
<summary>List all 31 tasks, build an offline gallery or export video</summary>

Run from the repository root. Video output requires OpenGL and a new output path. The gallery includes 13 nominal demonstrations and a second roll for comparison. Open the generated `index.html` locally. Use `sim.montage` for the five motion panels and `sim.preview` for the two walks compared below. See the [rendering notes](sim/ACTIONS.md#重建首页动图) and [simulator options](sim/README.md).

```sh
uv run --project sim --locked python -m sim --list
uv run --project sim --locked python -m sim --task long --speed 0.16 --seed 73 --family 3
uv run --project sim --locked --extra video python -m sim.gallery
uv run --project sim --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
uv run --project sim --locked --extra video python -m sim.montage runs/panels
uv run --project sim --locked --extra video python -m sim.preview walk.gif
```

</details>

## How the controller works

The [walking controller](policies/night01_main/controller.c) runs at 50 Hz. Its 61 inputs include gravity direction, angular velocity, joint angles and velocities, the previous action and current commands. It estimates how the body is tipping, manages starts, turns and stops, and outputs 14 raw actions relative to HOME. The [execution layer](experiment01/engine.c#L105-L145) applies scaling, filtering and joint limits. Only onboard observations and commands reach the controller. The simulator keeps true contact states and injected delays for evaluation.

### How the agent improved stopping

A stop command can arrive mid-stride. In [development replays](experiment01/SEVEN.md), some robots had both feet on the ground while the torso rocked further with each swing. The agent used gyro readings to [predict posture a few milliseconds ahead](policies/night01_main/controller.c#L653-L681) and compared the result with extending the step.

Each variant faced [4,608 trials](experiment01/PROGRESS.md#1-月-1-日-0239) on the same 512 virtual robots. A 15 ms prediction **reduced falls from 48 to 27 and raised passes from 4,412 to 4,466**. Extending the step gave just 24 falls but missed the braking criterion 355 times. Picking a controller required checking both balance and stopping distance.

The [iteration log](experiment01/OPTIMIZATION_LOG.md) and [controller history](experiment01/CONTROLLER_EVOLUTION.md) trace these decisions. These figures describe development runs. Only one candidate entered the blind evaluation, frozen before disclosure.

## Round 1 blind evaluation

The official V1 evaluation covered **95 groups, 37,376 scenarios and 89,600 policy runs** including comparisons. Each row below represents 1,024 runs per policy with matched virtual robots, surfaces, disturbances and commands. Early terminations count in the denominator.

| Task | Code passes | Code falls | ONNX export passes | ONNX execution passes |
|---|---:|---:|---:|---:|
| Short 0.12 m/s (supplementary) | 1,024 | 0 | 217 | 327 |
| Short 0.16 m/s | 1,024 | 0 | 118 | 454 |
| Short 0.20 m/s | 1,024 | 0 | 36 | 274 |
| Disturbed stance, 600 s | 819 | 0 | 24 | 35 |
| 10 m at 0.16 m/s | 848 | 2 | 0 | 0 |
| 10 m at 0.20 m/s | 891 | 2 | 0 | 0 |
| 50 start–stop cycles | 304 | 5 | 0 | 2 |

The two ONNX columns simulate the same velstand model at scale 1. Head and leg filters are 1 / 1 for export and 0.5 / 0.7 for execution. Strict scoring checks both task performance and hard failures. Out-of-range requests, insufficient travel, heading errors or poor stops can all fail a run. [Failure counts and confidence intervals](experiment01/evidence/official01_walk.md)

At the two main short-walk speeds of 0.16 and 0.20 m/s, the C controller’s 95th percentile stopping distances were **30.61 and 31.99 mm**, reductions of 15.37% and 15.15% from the ONNX export configuration. Eight of 14 separate directional tasks met their targets, including forward and backward walking, right sidesteps, turns in either direction, both arcs and reversing a turn in place. [Full report](experiment01/REPORT.md)

## Hardware progress

2027-01-01 · Both service revisions use the frozen `night01_main` policy. These integration tests took place after Round 1 and are separate from the blind evaluation.

| Version | Test environment | Result |
|---|---|---|
| [q08 gamepad walking](real/Q08.md) | One physical HD1910 | The robot responded to forward, reverse, lateral and turning commands in both directions. Three control intervals produced **5,961 walk frames**. Torque was confirmed off at the end |
| [q09 gamepad actions](real/Q09.md) | Mock bus on a Linux host | 20 scenarios including a single process running all eight actions and returning to walk after each. [Later field observations](terrain/PROTOCOL.md) lack per-episode floor labels and external tracking |

q08 spent about 188 seconds under torque, including HOME and waiting. Stationary samples after stick release showed roughly 0.64° of tilt. Peak forward and turn commands were about 0.298 m/s and 1.50 rad/s. No external measurement of speed or distance was available. The operator reported a positive experience. A matched hardware comparison with ONNX is still missing.

The [event timeline](real/evidence/q08-events.csv) shows three `fallen=true` transitions during the walking intervals and two more after the last interval. ID 11 recorded 34 additional read timeouts. The causes of the flags remain unknown, so the record cannot establish a flat-ground fall rate. q09 retains existing button mappings. Mock tests cover commands, writes and interlocks. They do not establish balance under load or autonomous recovery.

## Current limitations

**Both main short walks passed. All four endurance tasks fell short. Round 1 recommended retaining the original policy. The later single-robot trial leaves that verdict unchanged.** The [acceptance criteria](docs/acceptance.current.md) require ≥99% overall, ≥98% in every condition family and zero hard failures for each main task.

- **Walking accuracy.** The minimum travel for a short walk is 40% of integrated commanded distance. At 0.20 m/s, median speed over the four seconds including startup was 0.126 m/s. The official peak lateral limit over 10 m is 50 cm. At the advanced 30 cm limit, 597 and 646 runs passed in speed order.
- **Stance and stopping.** Across 1,024 ten-minute disturbed stance trials, the robot never fell but exceeded cumulative slip limits 203 times. In 719 repeated-stop trials, the within-trial 95th percentile stopping distance exceeded 30 mm. Across the seven core tasks, the C controller fell 9 times in 7,168 trials. Neither original configuration fell. The separate directional tests recorded 4 more falls for the C controller.
- **Skills and recovery.** Crouching and chest motion met their own criteria among eight skills. Neither had a matched original baseline. Grasping remains untested in `ground_pick`. Get-ups require an external clearance signal. In 24 trials, the controller did not confirm stability in time. [Per-skill results and sources](docs/POLICY_PROVENANCE.md)
- **Policy origins.** Our long-term goal is [0 NN, 0 RL](docs/PRINCIPLES.md). The controller runs independently of neural networks. During development we fitted some feedback for walking, sitting and standing, and rolling from ONNX demonstrations. Both kicks reused teacher-derived balance feedback. The full development history has yet to receive a separate 0 RL audit.

### Two walks with the same policy

![Two virtual robots receive the same 0.16 m/s command. One walks ahead while the other reverses and loses balance.](docs/walk.gif)

*The first 4.82 seconds of two simulated 10 m walks at a commanded 0.16 m/s. The x readout measures forward displacement from the start. Left, `r004096` went on to finish 10 m. Right, `r004852` moved forward, reversed and crossed the fall threshold.*

Eight of the [nine core falls](experiment01/FAILURES.md) showed instability during stopping. The remaining case was the startup failure on the right. All nine scenarios and verdicts are available. Seven include recorded frame-by-frame poses.

<details>
<summary><strong>Forward roll</strong> · Two landings from the same camera angle</summary>

![The nominal robot ends on its back after 271.6 degrees, while the other stands after 360.1 degrees](docs/sim/roll.gif)

The nominal robot on the left rolled 271.6° and ended on its back. Archived case `r023296` on the right rotated 360.1° and stood up. Of 768 standard trials, 523 completed the rotation and 312 passed the full test including a stable recovery.

</details>

[V2](experiment01/V2_COMPARISON.md) explored scoring sensitivity on the same data. The official V1 scores stand. [Post-blind variant 8](experiment01/RESCUE.md) fell 57 times on 192 new robots versus 52 for the frozen version. We rejected it.

### From simulation to hardware

[Transfer tests](experiment01/TRANSFER.md) varied mass distribution, centers of mass, mounting offsets, servo asymmetry, voltage, thermal derating, floors and delays. Some ranges were exploratory and still need [physical calibration](docs/sim2real.md). [Earlier hardware observations](experiment01/P0.md) involved a different controller. The later q08 trial cannot establish a success rate across robots. It did not evaluate a measured 10 m walk or the full action set. [Hardware integration and test scope](real/README.md)

## Reproduce the results

These commands repeat the two runs in the [walk comparison](#two-walks-with-the-same-policy). The [renderer](sim/preview.py) uses the same case IDs. Both should exit successfully on the reference platform. The left case returns `passed: true`. The right returns `passed: false` with `fall` in `results.code.hard`. The `--require-exact` flag checks trajectory digest and verdict against the archive. Use `--require-pass` to require a successful motion.

```sh
uv run --project sim --locked python -m sim --case r004096 --require-exact
uv run --project sim --locked python -m sim --case r004852 --require-exact
```

<details>
<summary>Batch checks, platform differences and optional ONNX comparison</summary>

These commands check 11 locomotion cases, 148 action and recovery cases, and all 19,456 action and recovery cases, respectively. The default action sample is 24 cases. Every action check also runs 13 nominal preflights.

```sh
uv run --project sim --locked python -m sim.check --extended --exact
uv run --project sim --locked python -m sim.action_check --extended --exact
uv run --project sim --locked python -m sim.action_check --all --exact
```

The reference platform is Windows x64, CPython 3.12.9 and MuJoCo 4.2.0. All 11 locomotion trajectories and verdicts matched there, including two falls. The [previous full check](sim/ACTIONS.md) also matched all 9,216 skill and 10,240 recovery cases, including failures. WSL Ubuntu 24.04 matched 9/11 locomotion verdicts and 0/11 trajectory digests. Neither fall reproduced there. For cross-platform comparisons, inspect `same_trajectory` and `same_verdict` in `results.code.reference`.

Only the [velstand digest](assets.lock.json) is included. With an authorized model, `--model` verifies its digest before running both original configurations separately. This option works for locomotion without a viewer or video output.

```sh
uv run --project sim --locked --extra baseline python -m sim --case r000000 --model /path/to/policy.onnx
```

</details>

| Directory | Purpose |
|---|---|
| [sim/](sim/README.md) | Standalone simulation, replay and verification. Replace `repro` with `sim` in both the project path and the Python module name |
| [policies/](policies/README.md) | C source, constants and manifest shared by simulation and hardware integration. Verify the frozen copy with `python -I -S policies/verify.py` |
| [real/](real/README.md) | control.69 adapter, q01–q09 history, walking observations and mock bus tests. Default builds refuse real hardware |
| [experiment01/](experiment01/REPORT.md) | Round 1 research, frozen candidate, original scoring and failure records. The original ID `night01_main` is retained |

## Audit and license

- [Round 1 scope](CHALLENGE.current.md) · [Research plan](docs/plan.md) · [Scoring](docs/acceptance.current.md) · [LLM use](docs/LLM_USAGE.md)
- [Early experiments](docs/references.md#m0-开发记录) · [Development controller](docs/controller.md) · [Progress](experiment01/PROGRESS.md) · [Milestones](experiment01/MILESTONES.md) · [Registry](experiment01/EXPERIMENT_REGISTRY.csv) · [Iteration log](experiment01/OPTIMIZATION_LOG.md) · [Lineage](experiment01/CONTROLLER_EVOLUTION.md) · [Offline viewer](experiment01/REVIEW.html)
- The [original brief](CHALLENGE.md) and [original criteria](docs/acceptance.md) retain their frozen wording. Branch `experiment/night01`, candidate `331cdb0`, [freeze](experiment01/FROZEN.json) tag `night01/frozen` (`04378a3`), official results `fd575d4`. For the shallow clone above, run `git fetch --unshallow --tags` before the [historical audit](experiment01/REPRODUCE.md). Git contains selected replays and summaries. Some large files remain local.
- Original contributions use [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license that excludes specified parties. Third-party code and robot geometry have separate terms. See [NOTICE](NOTICE) and [references](docs/references.md).
