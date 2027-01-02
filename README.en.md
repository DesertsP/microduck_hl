# Microduck-HL · Code Is the Policy

[中文](README.md) · **English**　|　[Milestones](#milestones) · [Simulation gallery](#simulation-gallery) · [Comparison](#code-policy-vs-nn-policy) · [Hardware](#hardware-progress) · [Quick start](#run-a-simulation) · [How it works](#how-the-controller-works) · [Docs](docs/INDEX.md)

**Can an AI write the code that makes a biped walk?** Microduck-HL explores that question with an 820 g Microduck. Inspired by Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/), we let an AI agent study walks and falls in MuJoCo, revise the code and try it on a fresh set of virtual robots.

**Code Policy (HL Policy)** uses [explicit rules](policies/night01_main/controller.c) to time steps, place the feet and keep balance. **NN Policy (RL Policy)** computes actions with a neural network trained by reinforcement learning. Both update targets for 14 joints 50 times per second.

## Code Policy vs NN Policy

**Both policies stayed upright through 60 light pushes in every ten-minute standing trial.** Code Policy held position better, drifted less on straight walks and moved less after stop commands. NN Policy fell less often during repeated stops and seated trials and returned upright faster after falls.

| Matched simulations | Code Policy | NN Policy |
|---|---:|---:|
| [Stand for 10 minutes](experiment01/V2_COMPARISON.md) without falling | 1,024/1,024 | 1,024/1,024 |
| Recover balance on time after all 60 pushes | 1,016/1,024 | **1,024/1,024** |
| Finish with both feet within 5 cm of their starting positions | **1,022/1,024** | 716/1,024 |
| [Walk straight for 4 seconds](experiment01/V2_COMPARISON.md), lateral drift (P95) | **48.5 mm** | 224.2 mm |
| Same walk, maximum horizontal displacement within 2 s of the stop command (P95) | **32.0 mm** | 44.1 mm |
| [Finish all 50 start-stop cycles](experiment01/V2_COMPARISON.md) | 1,019/1,024 | **1,024/1,024** |
| Median of per-trial P95 stopping distances in completed trials | **32.32 mm** | 40.03 mm |
| [Sit, wait and stand](sit/V6.md), falls in 2,688 trials | 133 | **39** |
| [Move under pushes](fusion/REPORT.md), falls in 27,216 trials | **6,522** | 8,091 |
| [Time from fall to upright](fusion/REPORT.md), median among successful recoveries | 2.50 s | **1.54 s** |
| Fall again after getting up, excluding second pushes | 9/1,471 | **0/1,754** |
| Keep walking or turning after a fall when required | **1,030/1,172** | 778/1,388 |
| [Complete a 24-second task](fusion/REPORT.md) involving sustained motion, a second push, stopping or cancellation | **3,370/4,032** | 2,739/4,032 |

**Staying upright and reaching the finish line also differ.** In the [10 m walk](experiment01/V2_COMPARISON.md) at a commanded 0.20 m/s, Code Policy fell twice and NN Policy never fell. In 1,022 and 31 trials respectively, the robot advanced 10 m along the initial heading within 120 s and recorded the full two-second stop. NN Policy drifted sideways by more than 50 cm in 1,023 trials.

<details>
<summary>Why were the combined standing and start-stop scores lower? How were other tasks scored?</summary>

- **Standing** required returning to within 4° of upright within 1.5 s of each push ending and staying there for one second. Adding limits on peak tilt, body displacement and foot positions gave 1,015 passes (99.12%) for Code Policy and 716 (69.92%) for NN Policy. Of nine misses for Code Policy, eight exceeded the recovery deadline and two exceeded the foot and body limits, with one overlap. Of the 308 misses for NN Policy, 217 exceeded only the foot limit and 91 also exceeded the 5 cm body displacement limit.
- **Repeated stops** required the 95th percentile (P95) of 50 stopping distances to stay within 40 mm and every stop within 50 mm. Checks also covered starting, foot contact and settling. Code Policy passed 1,003 trials (97.95%) and NN Policy passed 508 (49.61%). NN Policy missed only the P95 threshold in 467 trials.
- **Seated trials** began with a shared approach. Each policy then controlled sitting down. Counts include 28 falls for Code Policy and 23 for NN Policy before the command to stand.
- **Recovery time** includes the wait for permission for Code Policy, which got up in 1,774 of 1,780 falls. NN Policy could rise immediately and got up in 2,128 of 2,134 falls. Starting simultaneously from 252 identical fallen poses, they got up 252 and 251 times, with respective medians of 1.41 and 1.38 s.
- **Resuming motion** counts each policy’s own falls with an active task, including second pushes. Progress had to reach 40% of the command both after recovery and in the last four seconds. Checks also covered steps, slip or forward progress while turning, a stable finish and no repeat fall.

</details>

Standing and walking use the [first study, rescored](experiment01/V2_COMPARISON.md). Seated and push trials use their respective study versions. Short walks used a 0.20 m/s command. About 95% of values fall at or below P95. [Replay](fusion/replay.html) · [Recount from the archived trials](docs/check_readme.py)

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
| Sit, wait and stand | In 2,688 cases, falls dropped from 149 to 133 after revision. NN Policy fell 39 times. The revised Code Policy completed 93.86% of cases and NN Policy completed 91.26%. | [Controller](sit/confirm6/assist.c) · [Paired evaluation](sit/V6.md) · [Research log](sit/PROGRESS.md) |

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
