# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　|　[Simulation gallery](#simulation-gallery) · [Comparison](#pure-code-vs-reinforcement-learning) · [Hardware](#hardware-progress) · [Quick start](#run-a-simulation) · [How it works](#how-the-controller-works) · [Docs](docs/INDEX.md)

Microduck-HL grew out of Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/) ([中文](https://trinkle23897.github.io/beating-neural-nets/#zh)). We applied the article’s idea of heuristic learning to a biped, letting an AI coding agent rewrite the motion policy in response to simulation feedback. **Could a pure C controller match or beat Microduck’s original reinforcement learning policy on walking stability?**

We gave the agent [12 hours](docs/night-01.md) to study how an 820 g Microduck HD1910 takes a step, turns and stops in MuJoCo. It revised the controller autonomously and tested its changes on fresh virtual robots. The resulting policy computes an action every 20 ms using [C code](policies/night01_main/controller.c) and a [table of constants](policies/README.md). **It runs without neural networks, ONNX Runtime or cloud services.**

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

## Pure code vs reinforcement learning

**The C controller tracked a straighter path and stopped sooner on short walks. The original ONNX policy fell less often across seven core tasks.** In 7,168 runs per policy, ONNX recorded **zero falls**. The C controller recorded **nine**, four on 10 m walks and five during repeated starts and stops.

The table focuses on **short walks commanded at 0.20 m/s**. Each policy ran the same 1,024 simulated cases with one second standing, four seconds of forward command and two seconds to stop. Neither policy fell in this task. We compared the frozen `night01_main` controller with velstand ONNX at scale 1, with head and leg filter coefficients of 0.5 and 0.7.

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

## Hardware progress

[On one HD1910 running q08](real/Q08.md), the robot responded to forward, reverse, lateral and turning commands. The controller wrote 5,961 walking frames across three sessions. No external trajectory or matched hardware baseline was available to establish speed, distance or fall rate.

[Field observations with q09](terrain/FIELD.md) suggest steady forward walking on wood. Walking on mats, standing from sitting and starting to reverse remain fall risks. See the [terrain study](terrain/README.md).

## Run a simulation

The demo runs the frozen first-round controller, `night01_main`.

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
| Walking and reversing | Across 10,552 cases, G37 + RR01 reduced falls by 37.6% relative to q09. RR01 added 24 passes over G37 alone with no additional falls. | [Controller](v2/g37/original/merged.c) · [Integration tests](v2/g37/README.md) · [Reverse study](rr/README.md) |
| Rising from a seat and braking | Two offline C candidates are compared with sitstand ONNX under the original and matched handoffs. The analysis tracks pitch rate, double support and stability after walking resumes. | [Sit-to-stand](q13/README.md) · [Braking](brake/MECHANISM.md) · [Calibration](brake/CALIBRATION.md) |
| **Fusion lifecycle study** | In 4,032 simulated tasks, success rose from 72.77% with soft to **83.58%**. Repeat falls without a second push fell from 2.84% to 0.61%. Fusion matched or beat RL at 8 of 9 impulse levels. Strict resumption reached 87.88%, and seated trials had 14 more falls. The default controller is unchanged. | [Dashboard](fusion/dashboard.html) · [Replay](fusion/replay.html) · [Blind evaluation](fusion/REPORT.md) · [C export](fusion/README.md) |
| Balance under disturbance (previous soft study) | Across 27,216 matched trials, fall rates were 51.95% for G37 + RR01, 24.26% for the C candidate and 29.78% for RL. The candidate met the target at 7 of 9 levels, missing the two lightest. The default stays unchanged. | [Dashboard](advance/dashboard.html) · [Evaluation](advance/REPORT.md) · [Earlier study](impulse/README.md) |
| Getting up and resuming motion (previous soft study) | In 365 trials where all three fell, the C candidate and RL returned upright in a median 3.90 and 1.52 seconds. They resumed motion in 352 and 295 trials. A stop during get-up interrupts the candidate’s recovery. | [Replay](advance/journey.html) · [24-second trials](advance/LONG.md) · [Study](advance/README.md) |
| Sit-to-stand | In 2,688 cases, V5, V6 and the original ONNX policy fell 149, 133 and 39 times respectively. V6 completed 93.86% of cases and ONNX completed 91.26%. | [Controller](sit/confirm6/assist.c) · [Paired evaluation](sit/V6.md) · [Research log](sit/PROGRESS.md) |

Relative to q09, the combined walking policy still had [two new falls](v2/g37/original/replays.csv) on 10 m mat walks. The walking evaluation used q09 for sit-to-stand. V6 was evaluated separately. These results do not establish hardware readiness for a combined controller.

## Current limitations

In the [first-round report](experiment01/REPORT.md), both main short walks passed and all four endurance tasks missed the [formal criteria](docs/acceptance.current.md).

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

## Audit and license

[Documentation and versions](docs/INDEX.md) · [Reproduction](docs/REPRODUCE.md) · [Policy provenance](docs/POLICY_PROVENANCE.md) · [Hardware adapter](real/README.md)

Original contributions use [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license that excludes specified parties. Third-party code and robot geometry have separate terms. See [NOTICE](NOTICE) and [references](docs/references.md).
