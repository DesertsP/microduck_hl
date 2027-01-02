# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　|　[Hardware](#hardware-progress) · [Milestones](#milestones) · [Simulation gallery](#simulation-gallery) · [Comparison](#code-policy-vs-nn-policy) · [Quick start](#run-a-simulation) · [How it works](#how-the-controller-works) · [Docs](docs/INDEX.md)

**Can an AI write the code that makes a biped walk?** Microduck-HL explores that question with an 820 g Microduck. Inspired by Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/), we let an AI agent study walks and falls in MuJoCo, revise the code and try it on a fresh set of virtual robots.

**Code Policy (HL Policy)** uses [explicit rules](policies/night01_main/controller.c) to time steps, place the feet and keep balance. **NN Policy (RL Policy)** computes actions with a neural network trained by reinforcement learning. Both update targets for 14 joints 50 times per second.

## Hardware progress

[![Microduck getting up and walking on a padded mat](docs/hardware/microduck.webp)](docs/hardware/microduck.mp4)

[▶ Watch with sound (39 seconds)](docs/hardware/microduck.mp4)

## Code Policy vs NN Policy

**Code Policy had a 5.8 percentage point lower fall rate when pushed in motion. NN Policy had a 3.5 percentage point lower fall rate when sitting down and standing up.** Both stayed upright in all 1,024 [ten-minute standing trials](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/V2_COMPARISON.md), each with 60 light pushes.

| Simulation metric | Trials per policy | Code Policy | NN Policy |
|---|---:|---:|---:|
| [Walk straight for 4 seconds](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/V2_COMPARISON.md), lateral drift (P95) | 1,024 | 48.5 mm | 224.2 mm |
| [Sit, wait and stand](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V6.md), fall rate | 2,688 | 4.95% | 1.45% |
| [Move under pushes](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md), fall rate | 27,216 | 23.96% | 29.73% |
| [Rise from identical poses](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md), success rate and median time | 252 | 100% · 1.41 s | 99.60% · 1.38 s |
| [Resume walking or turning after a fall](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md), success rate | 717 | 87.87% | 55.93% |
| [24-second tasks](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md), completion rate | 4,032 | 83.58% | 67.93% |

The 24-second tasks cover sustained motion, a second push, stopping and cancellation. At a commanded 0.20 m/s, about 95% of straight walks stayed at or below the listed final drift. The get-up test timed successful recoveries from simultaneous clearance. The separate resumption test used the 717 sustained-motion trials in which both versions of Code Policy and NN Policy fell. Success required progress on the original command through the final four seconds without falling again.

Each row uses the versions from the linked study. [Watch a replay](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/replay.html) · [Recount the trials](docs/check_readme.py)

## Milestones

| Milestone | Observation | What changed |
|---|---|---|
| [First hour](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/MILESTONES.md) | The robot walked straight in simulation with Code Policy. | It showed less lateral drift than NN Policy on the same test. |
| [First hardware deployment](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/P0.md) | It worked on the first try. The robot stood without support and then walked steadily forward under joystick control. | The operator couldn’t steer yet. Backward steps, sidesteps and turns became the next priorities. |
| [After 12 hours](docs/night01/schedule.md) | Short walks looked straight. Long walks and repeated stops exposed instability. | Code Policy had a [0.13% fall rate](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FAILURES.md) across 7,168 trials. All falls occurred on 10 m walks or during repeated starts and stops. |
| [Testing on wood and mats](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/FIELD.md) | The operator saw steady forward walking on wood but falls on mats and within the first two backward steps. | We tested surfaces separately and revised reverse starts. [The revised gait](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/README.md) recorded 37.6% fewer falls than the field version in 10,552 paired simulations. |
| [Push recovery](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/REPORT.md) | Could the robot stay upright when pushed mid-stride? | We compared nine impulse levels against NN Policy. First falls dropped from 51.95% with the previous gait to 24.26% with Code Policy. NN Policy still led at the two lightest levels. |
| [User review of the replay](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/journey.html) | A user noticed NN Policy getting back up while the robot running Code Policy lay still. The seven-second replay omitted the get-up routine for Code Policy. | We connected the service and ran [24-second trials](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/LONG.md). Across 365 shared falls, median time to upright was 3.90 s for Code Policy and 1.52 s for NN Policy. |
| [Getting up and walking again](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/RECORD.md) | A robot could fall again after getting upright or stop after a few steps. | We optimized balance, impact protection, get-up and resumption together, allowing steps during the rise and scoring actual progress on the original task. Across [4,032 trials](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/dashboard.html), the Code Policy completion rate rose from 72.77% to 83.58%. |

## Simulation gallery

![Four fixed cameras show a backward walk, a left sidestep, a counterclockwise turn and a left arc](docs/sim/steering.gif)

*The top row shows a backward walk and a left sidestep. The bottom row shows a left turn in place and a left arc. Each fixed camera shows a four-second command and the stop that follows. The readouts show displacement along the robot’s own axes or heading change during the command.*

All 16 demonstrations of the first-round policy use the nominal robot (seed 0). Each tile shows an independent simulation, with the task name on the left and a measurement on the right. Shorter clips hold their final pose until the group finishes.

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

<details>
<summary><strong>Flamingo</strong> · Brief lift and sustained single-leg balance in a separate simulation study</summary>

![V2 briefly lifts the right foot on the left. V3 holds it about 3 cm above the ground on the right.](docs/sim/flamingo.gif)

On the same nominal robot, the longest continuous hold at 25–35 mm of right-foot clearance increased from **0.135 s** with V2 to **2.535 s** with V3. Of 48 fresh virtual robots, 43 completed the two-second hold and settled on both feet. V3 fell five times and V2 fell once. Four V3 completions included a small excursion beyond the simulated left hip roll limit. This skill is for offline research only.

[Reproduction and source](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/flamingo/README.md) · [Paired results and joint margins](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/flamingo/REPORT.md)

</details>

## Run a simulation

The demo runs [Code Policy from the first round](policies/night01_main/controller.c).

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/). The first run installs locked dependencies and compiles Code Policy. The default simulation needs only a CPU. No robot, GPU or model files are required.

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --locked python -m sim --require-pass
```

The command prints JSON. The robot stands for one second, receives a 0.20 m/s command for four seconds and has two seconds to settle. On the reference Windows x64 system, expect `passed: true` and 350 frames. Forward travel (`results.code.dx`) is about 0.499 m and stopping distance (`results.code.stop`) about 0.0128 m.

**Watch a motion.** On a graphical desktop, `--view` replays the simulation you just ran. Close each window before running the next command. Omit `--view` and `--rate` for numerical output alone.

```sh
uv run --locked python -m sim --task pivot --view
uv run --locked python -m sim --task kick_left --view --rate 0.5
uv run --locked python -m sim --task rise_front --view
uv run --locked python -m sim --task hop_stable --view --rate 0.25
```

[Tasks and options](sim/README.md) · [Video export](sim/ACTIONS.md) · [Reproduction and platform notes](docs/REPRODUCE.md)

## How the controller works

[Code Policy](policies/night01_main/controller.c) runs at 50 Hz. Its 61 inputs include gravity direction, angular velocity, joint angles and velocities, the previous action and current commands. It estimates how the body is tipping, manages starts, turns and stops, and outputs 14 raw actions relative to HOME. The [execution layer](sim/engine/engine.c#L105-L145) applies scaling, filtering and joint limits. Only onboard observations and commands reach the controller. The simulator keeps true contact states and injected delays for evaluation.

### How the agent improved stopping

A stop command can arrive mid-stride. In [development replays](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/SEVEN.md), some robots had both feet on the ground while the torso rocked further with each swing. The agent used gyro readings to [predict posture a few milliseconds ahead](policies/night01_main/controller.c#L653-L681) and compared the result with extending the step.

Each variant faced [4,608 trials](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/PROGRESS.md#1-月-1-日-0239) on the same 512 virtual robots. A 15 ms prediction **reduced the fall rate from 1.04% to 0.59%**. Extending the step lowered it to 0.52%, but 7.70% of trials missed the braking criterion. Picking a controller required checking both balance and stopping distance.

The [iteration log](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/OPTIMIZATION_LOG.md) and [controller history](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/CONTROLLER_EVOLUTION.md) trace these decisions. These figures describe development runs. Only one candidate entered the blind evaluation, frozen before disclosure.

## Research by motion

- Walking and reversing · [Gait tests](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/v2/g37/README.md) · [Starting in reverse](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/rr/README.md)
- Sitting and standing · [Seated trials](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/V6.md) · [Forward momentum](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/brake/MECHANISM.md) · [Backward falls on hardware](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/brake/CALIBRATION.md)
- Pushes and recovery · [Walking under pushes](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/REPORT.md) · [Getting back up](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/advance/LONG.md) · [Resuming the task](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md) · [Rewards](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REWARDS.md)

## Current limitations

In the [first-round report](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md), both main short walks passed and all four endurance tasks missed the [formal criteria](docs/acceptance.current.md).

- **Skills and recovery.** Crouching and chest motion met their own criteria among eight skills. Neither had a matched NN Policy baseline. Grasping remains untested in `ground_pick`. Get-ups require an external clearance signal. Stability confirmation timed out in 0.78% of 3,072 first-round trials. [Per-skill results and sources](docs/POLICY_PROVENANCE.md)

### Two walks with the same policy

![Two virtual robots receive the same 0.16 m/s command. One walks ahead while the other reverses and loses balance.](docs/sim/walk.gif)

*The first 4.82 seconds of two simulated 10 m walks at a commanded 0.16 m/s. The x readout measures forward displacement from the start. Left, `r004096` went on to finish 10 m. Right, `r004852` moved forward, reversed and crossed the fall threshold.*

Eight of the [nine core falls](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/FAILURES.md) showed instability during stopping. The remaining case was the startup failure on the right. All nine scenarios and verdicts are available. Seven include recorded frame-by-frame poses.

<details>
<summary><strong>Forward roll</strong> · Two landings from the same camera angle</summary>

![The nominal robot ends on its back after 271.6 degrees, while the other stands after 360.1 degrees](docs/sim/roll.gif)

The nominal robot on the left rolled 271.6° and ended on its back. Archived case `r023296` on the right rotated 360.1° and stood up. Of 768 standard trials, 68.1% completed the rotation and 40.6% passed the full test including a stable recovery.

</details>

## Audit and license

[Documentation and versions](docs/INDEX.md) · [Architecture](docs/ARCHITECTURE.md) · [Reproduction](docs/REPRODUCE.md) · [Policy provenance](docs/POLICY_PROVENANCE.md) · [Hardware adapter](real/README.md)

Original contributions use [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license that excludes specified parties. Third-party code and robot geometry have separate terms. See [NOTICE](NOTICE) and [references](docs/references.md).
