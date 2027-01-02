# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　|　[Milestones](#milestones) · [Simulation gallery](#simulation-gallery) · [Comparison](#pure-code-vs-reinforcement-learning) · [Hardware](#hardware-progress) · [Quick start](#run-a-simulation) · [How it works](#how-the-controller-works) · [Docs](docs/INDEX.md)

Microduck-HL grew out of Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/) ([中文](https://trinkle23897.github.io/beating-neural-nets/#zh)). Every 20 ms, a C controller decides how to move an 820 g biped. We let an AI agent revise the code after each round of MuJoCo tests and compared it with the robot’s original reinforcement learning policy (RL).

**The robot completed 436 more tasks in the same 4,032 simulations after we changed how it got back up.** The [push recovery controller](advance/frozen/controller.c) adjusts foot placement to keep the robot upright. The [get-up and walk controller](fusion/flow.c) also lets it step as it rises. Both fell about as often when pushed, but the newer controller got up faster and fell again less often.

[Three-way replay](fusion/replay.html) · [Dashboard](fusion/dashboard.html) · [Blind evaluation](fusion/REPORT.md) · [C controller](fusion/README.md)

## Milestones

| Milestone | Observation | What changed |
|---|---|---|
| [First hour](experiment01/MILESTONES.md) | The robot walked straight in simulation under pure C control. | It showed less lateral drift than the original neural network on the same test. |
| [First hardware deployment](experiment01/P0.md) | It worked on the first try. The robot stood without support and then walked steadily forward under joystick control. | The operator couldn’t steer yet. Backward steps, sidesteps and turns became the next priorities. |
| [After 12 hours](docs/night-01.md) | Short walks looked straight. Long walks and repeated stops exposed instability. | Separate endurance and start-stop tests accounted for [all nine falls](experiment01/FAILURES.md) in 7,168 C trials. |
| [Testing on wood and mats](terrain/FIELD.md) | The operator saw steady forward walking on wood but falls on mats and within the first two backward steps. | We tested surfaces separately and revised reverse starts. [The revised gait](v2/g37/README.md) recorded 37.6% fewer falls than the field version in 10,552 paired simulations. |
| [Push recovery](advance/REPORT.md) | Could the robot stay upright when pushed mid-stride? | We compared nine impulse levels against RL. First falls dropped from 51.95% with the previous gait to 24.26% with the push recovery controller. RL still led at the two lightest levels. |
| [User review of the replay](advance/journey.html) | A user noticed RL getting back up while the C robot lay still. The seven-second replay omitted the C get-up service. | We connected the service and ran [24-second trials](advance/LONG.md). Across 365 shared falls, median time to upright was 3.90 s for the push recovery controller and 1.52 s for RL. |
| [Getting up and walking again](fusion/RECORD.md) | A robot could fall again after getting upright or stop after a few steps. | We optimized balance, impact protection, get-up and resumption together, allowing steps during the rise and scoring actual progress on the original task. |

## Pure code vs reinforcement learning

**Blind evaluation · 672 virtual robots, six tasks each.** Tasks covered sustained motion, a second push, stopping and cancellation. Sustained motion required measurable progress and a stable finish. Stops and cancellations required a stable halt. Native RL ran without an external wait for get-up permission.

| Metric | [Push recovery](advance/frozen/controller.c) | [Get-up and walk](fusion/flow.c) | Original neural network |
|---|---:|---:|---:|
| Full task success | 72.77% | **83.58%** | 67.93% |
| Kept walking or turning after a fall when required | 66.30% | **87.88%** | 56.05% |
| Repeat falls after getting upright, excluding second pushes | 2.84% | **0.61%** | 0% |
| Median time from fall to upright | 3.80 s | **2.50 s** | 1.54 s |

**How fast was the get-up itself?** In 252 separate trials, all controllers took over at clearance with identical fallen poses and action histories. Median times for the push recovery controller, the new controller and RL were **2.78, 1.41 and 1.38 s**, respectively, across 250, 252 and 251 successful recoveries.

**Did the new controller prevent more falls?** In a separate set of 27,216 moving push trials, the push recovery controller, the new controller and RL recorded 6,525, 6,522 and 8,091 falls. The new controller beat RL at seven levels, tied at one and recorded four more falls at 0.24 N·s.

**Backward walking is the next priority.** The new controller passed 1,030 of 1,172 trials. We checked foot changes and slip and required at least 40% of commanded progress both after standing up and in the final four seconds. Backward motion accounted for 74 of 142 failures. Checking only one second of progress, a stable finish and no repeat fall would yield 99.06%, hiding late slowdowns.

<details>
<summary>First benchmark · 7,168 runs per policy</summary>

**The C controller tracked a straighter path and stopped sooner on short walks. The original ONNX policy fell less often across seven core tasks.** In 7,168 runs per policy, ONNX recorded **zero falls**. The C controller recorded **nine**, four on 10 m walks and five during repeated starts and stops.

The table focuses on **short walks commanded at 0.20 m/s**. Each policy ran the same 1,024 simulated cases with one second standing, four seconds of forward command and two seconds to stop. Neither policy fell in this task. We compared the [first controller](policies/night01_main/controller.c) with velstand ONNX at scale 1, with head and leg filter coefficients of 0.5 and 0.7.

| Dimension | Metric | Pure C | Original ONNX |
|---|---|---:|---:|
| Capability | Basic walking completed | 1,024 / 1,024 | 1,017 / 1,024 |
| Capability | Median forward distance in 4 s | 503.7 mm | 460.2 mm |
| Capability | Median average forward speed including startup | 0.126 m/s | 0.115 m/s |
| Motion quality | P95 absolute lateral drift at the end | 48.5 mm | 224.2 mm |
| Motion quality | P95 absolute heading change | 5.89° | 52.03° |
| Motion quality | P95 stopping distance | 32.0 mm | 44.1 mm |
| Control requests | Runs with out-of-range requests before clipping | 0 / 1,024 | 51 / 1,024 |
| Control requests | P95 peak frame-to-frame joint target change after clipping | 22.35° | 21.91° |

Basic walking requires a timely start, at least four effective foot alternations, at least 0.32 m of forward travel and a stable stop. Drift and heading are reported separately. P95 means the 95th percentile. For target changes we take the largest absolute change across joints and adjacent frames per run, then compute P95 across runs. [Control targets](experiment01/engine.c#L125-L144) do not measure physical joint motion or hardware loads.

[Official V1 scoring](experiment01/evidence/official01_walk.md) combined direction, stopping and request compliance. The table separates them using the [post-hoc V2 analysis](experiment01/V2_COMPARISON.md), with speed and target changes calculated from the same [archived runs](experiment01/checkpoints/formal01/data/official01/stats.jsonl.gz). No new blind trials were run and the original scores stand.

</details>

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

The demo runs the [first controller](policies/night01_main/controller.c).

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

[Tasks and options](sim/README.md) · [Video export](sim/ACTIONS.md) · [Reproduction and platform notes](docs/REPRODUCE.md)

## How the controller works

The [walking controller](policies/night01_main/controller.c) runs at 50 Hz. Its 61 inputs include gravity direction, angular velocity, joint angles and velocities, the previous action and current commands. It estimates how the body is tipping, manages starts, turns and stops, and outputs 14 raw actions relative to HOME. The [execution layer](experiment01/engine.c#L105-L145) applies scaling, filtering and joint limits. Only onboard observations and commands reach the controller. The simulator keeps true contact states and injected delays for evaluation.

### How the agent improved stopping

A stop command can arrive mid-stride. In [development replays](experiment01/SEVEN.md), some robots had both feet on the ground while the torso rocked further with each swing. The agent used gyro readings to [predict posture a few milliseconds ahead](policies/night01_main/controller.c#L653-L681) and compared the result with extending the step.

Each variant faced [4,608 trials](experiment01/PROGRESS.md#1-月-1-日-0239) on the same 512 virtual robots. A 15 ms prediction **reduced falls from 48 to 27 and raised passes from 4,412 to 4,466**. Extending the step gave just 24 falls but missed the braking criterion 355 times. Picking a controller required checking both balance and stopping distance.

The [iteration log](experiment01/OPTIMIZATION_LOG.md) and [controller history](experiment01/CONTROLLER_EVOLUTION.md) trace these decisions. These figures describe development runs. Only one candidate entered the blind evaluation, frozen before disclosure.

## Research by motion

| Motion | Paired simulation results | Code and evidence |
|---|---|---|
| Walking and reversing | Across 10,552 cases, the revised gait reduced falls by 37.6% relative to the field version. Adjusting reverse starts added 24 passes with no additional falls. | [Controller](v2/g37/original/merged.c) · [Integration tests](v2/g37/README.md) · [Reverse study](rr/README.md) |
| Rising from a seat and braking | Two offline C candidates are compared with sitstand ONNX under the original and matched handoffs. The analysis tracks pitch rate, double support and stability after walking resumes. | [Sit-to-stand](q13/README.md) · [Braking](brake/MECHANISM.md) · [Calibration](brake/CALIBRATION.md) |
| Walking after standing up from a seat | Across 3,456 trials, the new controller recorded 170 falls against 156 for the previous standing motion followed by the push recovery controller. | [Results](fusion/REPORT.md) · [Reward analysis](fusion/REWARDS.md) |
| Balance under disturbance (push recovery study) | Across 27,216 matched trials, fall rates were 51.95% for the previous gait, 24.26% for the C candidate and 29.78% for RL. The candidate met the target at 7 of 9 levels, missing the two lightest. The default stays unchanged. | [Dashboard](advance/dashboard.html) · [Evaluation](advance/REPORT.md) · [Earlier study](impulse/README.md) |
| Getting up and resuming motion (push recovery study) | In 365 trials where all three fell, the C candidate and RL returned upright in a median 3.90 and 1.52 seconds. They resumed motion in 352 and 295 trials. A stop during get-up interrupts the candidate’s recovery. | [Replay](advance/journey.html) · [24-second trials](advance/LONG.md) · [Study](advance/README.md) |
| Sit-to-stand | In 2,688 cases, falls dropped from 149 to 133 after revision. The original neural network fell 39 times. The revised controller completed 93.86% of cases and ONNX completed 91.26%. | [Controller](sit/confirm6/assist.c) · [Paired evaluation](sit/V6.md) · [Research log](sit/PROGRESS.md) |

Compared with the field version, the combined walking policy still had [two new falls](v2/g37/original/replays.csv) on 10 m mat walks. The walking evaluation used the original sit-to-stand motion. We tested the revised motion separately. These results do not establish hardware readiness for a combined controller.

## Current limitations

In the [first-round report](experiment01/REPORT.md), both main short walks passed and all four endurance tasks missed the [formal criteria](docs/acceptance.current.md).

- **Skills and recovery.** Crouching and chest motion met their own criteria among eight skills. Neither had a matched original baseline. Grasping remains untested in `ground_pick`. Get-ups require an external clearance signal. In 24 trials, the controller did not confirm stability in time. [Per-skill results and sources](docs/POLICY_PROVENANCE.md)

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
