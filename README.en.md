# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　|　[Milestones](#milestones) · [Simulation gallery](#simulation-gallery) · [Comparison](#code-policy-vs-nn-policy) · [Hardware](#hardware-progress) · [Quick start](#run-a-simulation) · [How it works](#how-the-controller-works) · [Docs](docs/INDEX.md)

**Can an AI write the code that makes a biped walk?** Microduck-HL explores that question with an 820 g Microduck. Inspired by Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/), we let an AI agent study walks and falls in MuJoCo, revise the code and try it on a fresh set of virtual robots.

**Code Policy (HL Policy)** uses [explicit rules](policies/night01_main/controller.c) to time steps, place the feet and keep balance. **NN Policy (RL Policy)** computes actions with a neural network trained by reinforcement learning. Both update targets for 14 joints 50 times per second.

## Code Policy vs NN Policy

**Code Policy walked straighter, stopped in less distance and fell less often when pushed mid-stride. NN Policy fell less often when rising from a seat, got back up faster after a fall and was less likely to fall again.**

The [10 m walk](experiment01/V2_COMPARISON.md) shows why we track both falls and progress. At a commanded 0.20 m/s, NN Policy never fell in 1,024 trials. It often strayed off course, though, and only 31 trials reached the finish in time with a full two-second stop record. Code Policy fell twice and reached that point in 1,022 trials. Of those, 891 also passed all requirements for heading, lateral drift, stopping and step alternation.

| What the robot did | Code Policy | NN Policy |
|---|---:|---:|
| [Stand for 10 minutes](experiment01/V2_COMPARISON.md), pass rate | **99.12%** | 69.92% |
| [Walk straight for 4 seconds](experiment01/V2_COMPARISON.md), final lateral drift (P95) | **48.5 mm** | 224.2 mm |
| [Stop on command](experiment01/V2_COMPARISON.md), stopping distance (P95) | **32.0 mm** | 44.1 mm |
| [Start and stop 50 times](experiment01/V2_COMPARISON.md), pass rate | **97.95%** | 49.61% |
| [Rise from a seat](sit/V6.md), falls in 2,688 trials | 133 | **39** |
| [Walk under pushes](fusion/REPORT.md), falls in 27,216 trials | **6,522** | 8,091 |
| [Get back up after a fall](fusion/REPORT.md), median time | 2.50 s | **1.54 s** |
| [Fall again without a second push](fusion/REPORT.md) | 0.61% | **0%** |
| [Keep walking or turning after a fall](fusion/REPORT.md) when required, success rate | **87.88%** | 56.05% |
| [Complete the task](fusion/REPORT.md) across 4,032 trials of sustained motion, second pushes, stops and cancellations | **83.58%** | 67.93% |

[Watch the recovery replay](fusion/replay.html) to see how getting upright differs from finishing the walk. The clock stops when the robot stands upright. Resuming the task also requires measurable progress in the commanded direction, including in the last four seconds. Code Policy waits for permission to get up. NN Policy can start immediately. When both started at the same time from identical fallen poses, median times were 1.41 s and 1.38 s respectively.

Each row compares matched simulations. Standing and walking figures come from the [first study, rescored](experiment01/V2_COMPARISON.md). Later studies tested seated rises, pushes and recovery with their own versions. Follow each link for the version and scoring rules. About 95% of observations fall at or below the P95 value.

## Milestones

| Milestone | Observation | What changed |
|---|---|---|
| [First hour](experiment01/MILESTONES.md) | The robot walked straight in simulation with Code Policy. | It showed less lateral drift than NN Policy on the same test. |
| [First hardware deployment](experiment01/P0.md) | It worked on the first try. The robot stood without support and then walked steadily forward under joystick control. | The operator couldn’t steer yet. Backward steps, sidesteps and turns became the next priorities. |
| [After 12 hours](docs/night-01.md) | Short walks looked straight. Long walks and repeated stops exposed instability. | Separate endurance and start-stop tests accounted for [all nine falls](experiment01/FAILURES.md) in 7,168 Code Policy trials. |
| [Testing on wood and mats](terrain/FIELD.md) | The operator saw steady forward walking on wood but falls on mats and within the first two backward steps. | We tested surfaces separately and revised reverse starts. [The revised gait](v2/g37/README.md) recorded 37.6% fewer falls than the field version in 10,552 paired simulations. |
| [Push recovery](advance/REPORT.md) | Could the robot stay upright when pushed mid-stride? | We compared nine impulse levels against NN Policy. First falls dropped from 51.95% with the previous gait to 24.26% with Code Policy. NN Policy still led at the two lightest levels. |
| [User review of the replay](advance/journey.html) | A user noticed NN Policy getting back up while the robot running Code Policy lay still. The seven-second replay omitted the get-up routine for Code Policy. | We connected the service and ran [24-second trials](advance/LONG.md). Across 365 shared falls, median time to upright was 3.90 s for Code Policy and 1.52 s for NN Policy. |
| [Getting up and walking again](fusion/RECORD.md) | A robot could fall again after getting upright or stop after a few steps. | We optimized balance, impact protection, get-up and resumption together, allowing steps during the rise and scoring actual progress on the original task. Code Policy completed 436 more tasks in [4,032 trials](fusion/dashboard.html) than in the previous round. |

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

[Reproduction and source](flamingo/README.md) · [Paired results and joint margins](flamingo/REPORT.md)

</details>

## Hardware progress

[On one HD1910](real/Q08.md), the robot responded to forward, reverse, lateral and turning commands. The controller wrote 5,961 walking frames across three sessions. No external trajectory or matched hardware baseline was available to establish speed, distance or fall rate.

[Field observations on wood and mats](terrain/FIELD.md) suggest steady forward walking on wood. Walking on mats, standing from sitting and starting to reverse remain fall risks. See the [terrain study](terrain/README.md).

[Two backward falls during sit-to-stand](brake/CALIBRATION.md) tested whether the simulator could predict the motion. A local fit reproduced the first event but accelerated too early on the second.

## Run a simulation

The demo runs [Code Policy from the first round](policies/night01_main/controller.c).

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/). The first run installs locked dependencies and compiles Code Policy. The default simulation needs only a CPU. No robot, GPU or model files are required.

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

[Tasks and options](sim/README.md) · [Video export](sim/ACTIONS.md) · [Reproduction and platform notes](docs/REPRODUCE.md)

## How the controller works

[Code Policy](policies/night01_main/controller.c) runs at 50 Hz. Its 61 inputs include gravity direction, angular velocity, joint angles and velocities, the previous action and current commands. It estimates how the body is tipping, manages starts, turns and stops, and outputs 14 raw actions relative to HOME. The [execution layer](experiment01/engine.c#L105-L145) applies scaling, filtering and joint limits. Only onboard observations and commands reach the controller. The simulator keeps true contact states and injected delays for evaluation.

### How the agent improved stopping

A stop command can arrive mid-stride. In [development replays](experiment01/SEVEN.md), some robots had both feet on the ground while the torso rocked further with each swing. The agent used gyro readings to [predict posture a few milliseconds ahead](policies/night01_main/controller.c#L653-L681) and compared the result with extending the step.

Each variant faced [4,608 trials](experiment01/PROGRESS.md#1-月-1-日-0239) on the same 512 virtual robots. A 15 ms prediction **reduced falls from 48 to 27 and raised passes from 4,412 to 4,466**. Extending the step gave just 24 falls but missed the braking criterion 355 times. Picking a controller required checking both balance and stopping distance.

The [iteration log](experiment01/OPTIMIZATION_LOG.md) and [controller history](experiment01/CONTROLLER_EVOLUTION.md) trace these decisions. These figures describe development runs. Only one candidate entered the blind evaluation, frozen before disclosure.

## Research by motion

| Motion | Paired simulation results | Code and evidence |
|---|---|---|
| Walking and reversing | Across 10,552 cases, the revised gait reduced falls by 37.6% relative to the field version. Adjusting reverse starts added 24 passes with no additional falls. | [Controller](v2/g37/original/merged.c) · [Integration tests](v2/g37/README.md) · [Reverse study](rr/README.md) |
| Rising from a seat and braking | Two revisions of Code Policy are compared with NN Policy under the original and matched handoffs. The analysis tracks pitch rate, double support and stability after walking resumes. | [Sit-to-stand](q13/README.md) · [Braking](brake/MECHANISM.md) · [Calibration](brake/CALIBRATION.md) |
| Walking after standing up from a seat | Across 3,456 trials, the revised Code Policy recorded 170 falls against 156 for the previous version of Code Policy paired with the earlier standing motion. | [Results](fusion/REPORT.md) · [Reward analysis](fusion/REWARDS.md) |
| Balance under disturbance (push recovery study) | Across 27,216 matched trials, fall rates were 51.95% for the previous gait, 24.26% for Code Policy and 29.78% for NN Policy. The candidate met the target at 7 of 9 levels, missing the two lightest. The default stays unchanged. | [Dashboard](advance/dashboard.html) · [Evaluation](advance/REPORT.md) · [Earlier study](impulse/README.md) |
| Getting up and resuming motion (push recovery study) | In 365 trials where all three fell, Code Policy and NN Policy returned upright in a median 3.90 and 1.52 seconds. They resumed motion in 352 and 295 trials. A stop during get-up interrupts the candidate’s recovery. | [Replay](advance/journey.html) · [24-second trials](advance/LONG.md) · [Study](advance/README.md) |
| Sit-to-stand | In 2,688 cases, falls dropped from 149 to 133 after revision. NN Policy fell 39 times. The revised Code Policy completed 93.86% of cases and NN Policy completed 91.26%. | [Controller](sit/confirm6/assist.c) · [Paired evaluation](sit/V6.md) · [Research log](sit/PROGRESS.md) |

Compared with the field version, the combined walking policy still had [two new falls](v2/g37/original/replays.csv) on 10 m mat walks. The walking evaluation used the original sit-to-stand motion. We tested the revised motion separately. These results do not establish hardware readiness for a combined controller.

## Current limitations

In the [first-round report](experiment01/REPORT.md), both main short walks passed and all four endurance tasks missed the [formal criteria](docs/acceptance.current.md).

- **Skills and recovery.** Crouching and chest motion met their own criteria among eight skills. Neither had a matched NN Policy baseline. Grasping remains untested in `ground_pick`. Get-ups require an external clearance signal. In 24 trials, the controller did not confirm stability in time. [Per-skill results and sources](docs/POLICY_PROVENANCE.md)

### Two walks with the same policy

![Two virtual robots receive the same 0.16 m/s command. One walks ahead while the other reverses and loses balance.](docs/walk.gif)

*The first 4.82 seconds of two simulated 10 m walks at a commanded 0.16 m/s. The x readout measures forward displacement from the start. Left, `r004096` went on to finish 10 m. Right, `r004852` moved forward, reversed and crossed the fall threshold.*

Eight of the [nine core falls](experiment01/FAILURES.md) showed instability during stopping. The remaining case was the startup failure on the right. All nine scenarios and verdicts are available. Seven include recorded frame-by-frame poses.

<details>
<summary><strong>Forward roll</strong> · Two landings from the same camera angle</summary>

![The nominal robot ends on its back after 271.6 degrees, while the other stands after 360.1 degrees](docs/sim/roll.gif)

The nominal robot on the left rolled 271.6° and ended on its back. Archived case `r023296` on the right rotated 360.1° and stood up. Of 768 standard trials, 523 completed the rotation and 312 passed the full test including a stable recovery.

</details>

## Audit and license

[Documentation and versions](docs/INDEX.md) · [Reproduction](docs/REPRODUCE.md) · [Policy provenance](docs/POLICY_PROVENANCE.md) · [Hardware adapter](real/README.md)

Original contributions use [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license that excludes specified parties. Third-party code and robot geometry have separate terms. See [NOTICE](NOTICE) and [references](docs/references.md).
