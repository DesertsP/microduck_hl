# Microduck-HL — Code Is the Policy

[中文](README.md) · [Run a simulation](repro/README.md) · [Skills and recovery](repro/ACTIONS.md) · [Policy provenance](docs/POLICY_PROVENANCE.md) · [Acceptance criteria](docs/acceptance.current.md) · [Full report](experiment01/REPORT.md)

**Can we make Microduck walk more reliably than its original neural controller just by writing code?**

When Microduck gets a stop command, one foot might still be in the air. Should it pull that foot back or take another half step? The controller runs at 50 Hz. Every 20 ms, a local C program reads 61 inputs including body orientation, joint state and motion commands, then computes the next targets for 14 joints. **That program is the policy.**

- **Goal · 0 NN, 0 RL.** Have a coding agent use feedback from physics simulations to improve the policy directly, match or surpass the original controller and create new motions without demonstrations.
- **Round 1 · Code-only execution, neural assistance during development.** The frozen `night01_main` policy runs [C code](experiment01/release/night01_main/controller.c) with a [table of constants](experiment01/release/night01_main/constants.bin). Some gains were fitted to offline outputs from the original ONNX models. All 3,072 short walks passed, but the controller fell 9 times across seven core tasks. **The full replacement failed acceptance. Keep the original controller.**

## Why would stopping make the robot fall?

In [several development failures](experiment01/SEVEN.md), both feet were back on the ground, yet the body kept pitching farther back and forth. Sensing and actuation take time. By the time the joints respond, the robot may be leaning even farther. Could the gyroscope tell us which way it was about to tip?

We added a [bounded orientation forecast](experiment01/predict.c) and compared variants on the same 512 simulated robots. Across [4,608 trials per variant](experiment01/PROGRESS.md#1-月-1-日-0239), looking 15 ms ahead cut falls from 48 to 27 and raised passes from 4,412 to 4,466. Letting the gait continue a little longer reduced falls to 24, but missed the braking criterion 355 times. The frozen omnidirectional controller ultimately used a 12 ms forecast parameter.

Our approach to **Heuristic Learning** draws on Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/). Study a failure, propose an explanation, change the policy code, replay the same conditions and then test on fresh machines. These numbers come from development runs on a controller that already used teacher-derived gains.

## Try it on a simulated Microduck HD1910

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/). The reference setup uses Windows x64, Python 3.12.9 and MuJoCo 4.2.0. The first run downloads pinned dependencies and compiles the C sources. The default simulation runs on CPU without a robot, GPU, ONNX model or sibling project.

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project repro --locked python -m repro --require-pass
```

The nominal robot stands for 1 second, walks under a 0.20 m/s command for 4 seconds and gets 2 seconds to stop. The Windows x64 reference gives `results.code.success = true`, 350 ticks, about 49.9 cm of travel and 12.8 mm of braking displacement. Commanded and measured speed differ.

| Try from the repository root | Command |
|---|---|
| Watch a pivot reversal on a graphical desktop | `uv run --project repro --locked python -m repro --task pivot --view` |
| Walk 10 m with floor and latency variation | `uv run --project repro --locked python -m repro --task long --speed 0.16 --seed 73 --family 3` |
| Recompute a recorded simulated fall | `uv run --project repro --locked python -m repro --case r004852` |
| Check 11 successes and failures for exact agreement | `uv run --project repro --locked python -m repro.check --extended --exact` |

The [standalone runner](repro/README.md) covers standing, straight walks, starts and stops, and 14 directional tasks. It also includes eight skills, a loaded seated start and four-way recovery. Continuous joystick stress tests and the full `robotd` service remain separate. Windows x64 matched 11/11 trajectory hashes and verdicts, including two falls. WSL Ubuntu 24.04 matched 9/11 verdicts and 0/11 hashes, reproducing neither fall.

The optional comparison requires your own authorized [velstand model](assets.lock.json). The runner checks its hash and runs it in separate episodes.

```sh
uv run --project repro --locked --extra baseline python -m repro --case r000000 --model /path/to/policy.onnx
```

## Watch individual skills and recovery

```sh
uv run --project repro --locked python -m repro --list
uv run --project repro --locked python -m repro --task kick_left --view --rate 0.5
uv run --project repro --locked python -m repro --task rise_right --view
uv run --project repro --locked --extra video python -m repro.gallery
uv run --project repro --locked python -m repro.action_check --exact
```

The [action guide](repro/ACTIONS.md) includes the complete command list. Choose `sitstand`, `crouch`, `idle_chest`, `ground_pick` (reach only), `kick_left`, `kick_right`, `hop_stable`, `roulade`, or `from_seated`. For recovery, choose `rise_front`, `rise_back`, `rise_left` or `rise_right`. Use `--mode block` to test a withheld clearance signal. Recovery requires both physical stability and controller confirmation. Omit `--view` to run without a desktop.

The gallery command renders new simulations with MuJoCo and prints the path to a local HTML page. Open it to select clips, slow down playback and inspect the JSON results. Video rendering needs OpenGL. With EGL available on a Linux server, set `MUJOCO_GL=egl`. Use `--extra video` with `python -m repro --task hop_stable --video runs/hop.mp4` to render one file.

On Windows the nominal forward roll stopped at about 272 degrees and failed. The gallery also includes a completed roll from a separate case, `r023296`. All 19,456 Windows skill and recovery trajectories, verdicts and shared metrics matched the archive, including failures. On WSL Ubuntu 24.04, the 24 sampled verdicts matched but the trajectories differed at the byte level. Use `repro.action_check` without `--exact` to compare verdicts only. The optional velstand model is restricted to walk trials.

## What passed in Round 1?

The [12-hour experiment](docs/night-01.md) froze one controller. The V1 blind evaluation covered 95 groups and 37,376 scenarios, with 89,600 policy runs including baselines. Each primary speed and endurance task required **≥99% overall, ≥98% per family and zero hard failures**. The table counts strict passes. Early terminations stay in the denominator.

| 1,024 trials per task and policy | Code | velstand export | velstand execution |
|---|---:|---:|---:|
| Short 0.12 m/s (supplementary) | 1,024 | 217 | 327 |
| Short 0.16 m/s | 1,024 | 118 | 454 |
| Short 0.20 m/s | 1,024 | 36 | 274 |
| Stand under disturbances for 600 s | 819 | 24 | 35 |
| 10 m · 0.16 m/s | 848 | 0 | 0 |
| 10 m · 0.20 m/s | 891 | 0 | 0 |
| 50 consecutive starts and stops | 304 | 0 | 2 |

- **Short walks passed. All four endurance tasks failed.** The minimum short-walk distance was 40% of integrated commanded speed. At the two primary speeds, P95 braking displacement fell by 15.37% and 15.15% versus export, below the 20% improvement target. The formal 10 m limit was 50 cm of peak absolute lateral deviation. At the 30 cm stretch target, 597 and 646 trials passed.
- **Falls and task failures measure different things.** In 7,168 trials per policy, code fell 9 times and each original profile fell 0 times. The originals still failed on target limits, distance and other criteria. Both used the same model at scale 1, with head/leg filters of 1/1 and 0.5/0.7 respectively. See [paired statistics](experiment01/evidence/official01_walk.md) and [failures](experiment01/FAILURES.md).
- **8/14 directional tasks passed and 3,048/3,072 get-ups from four lying positions succeeded.** Recovery requires external clearance and permission. Of eight additional skills, only `crouch` and `idle_chest` met their own simulation criteria. Neither had a matching original baseline. `ground_pick` tested reach only. Grasping remains unverified. See [per-skill origins and results](docs/POLICY_PROVENANCE.md).
- **No hardware success rate is available for the frozen build.** [Earlier hardware observations](experiment01/P0.md) involved another version. [V2](experiment01/V2_COMPARISON.md) rescored existing trials. [Post-blind variant 8](experiment01/RESCUE.md) fell 57 times versus 52 for the frozen version on 192 fresh machines and was rejected. V1 stands. [Transfer evidence](docs/sim2real.md) is insufficient for a hardware trial.

## What would count as success?

| Principle | How we check it |
|---|---|
| **Code-only policy** | Trace source and constants from sensors to joint targets, including SDK logic, estimation, transitions and protection. The controller must work without models or inference libraries. |
| **0 NN · Zero neural networks** | Keep design, parameter generation, selection and execution independent of neural policies. Exclude teacher demonstrations, distillation, inherited fitted tables and neural fallback. LLMs assist development only and never supply frame-by-frame actions. |
| **0 RL · Zero reinforcement learning** | Use no online or offline reinforcement learning to train a policy or value function. Tune explicit gains, timing and trajectories with documented objectives and update rules. |
| **Heuristic Learning** | Record failures, hypotheses, code changes, paired results and checks on fresh machines. Explain why changes were kept or rejected. |

Our [project principles](docs/PRINCIPLES.md) call for independent development and a policy freeze before any isolated comparison with the original. For new motions without a matching ONNX baseline, define observable effects, failure criteria and recovery requirements in advance and report them separately. For example, a variable-strength kick would need to produce two distinct ball speeds from the same ball position on the same robot and stay balanced after both kicks. Round 1 used teacher outputs for walking, sit-to-stand and rolling. Both kicks also reused teacher-derived balance feedback. Round 1 falls short of the full goal.

## Audit and license

- [Round 1 scope](CHALLENGE.current.md) · [Research plan](docs/plan.md) · [Scoring](docs/acceptance.current.md) · [LLM use](docs/LLM_USAGE.md)
- [Early experiments](docs/references.md#m0-开发记录) · [Development controller](docs/controller.md) · [Progress](experiment01/PROGRESS.md) · [Milestones](experiment01/MILESTONES.md) · [Registry](experiment01/EXPERIMENT_REGISTRY.csv) · [Iteration log](experiment01/OPTIMIZATION_LOG.md) · [Lineage](experiment01/CONTROLLER_EVOLUTION.md) · [Offline viewer](experiment01/REVIEW.html)
- The [original brief](CHALLENGE.md) and [original criteria](docs/acceptance.md) retain their frozen wording. Branch `experiment/night01`, candidate `331cdb0`, [freeze](experiment01/FROZEN.json) tag `night01/frozen` (`04378a3`), official results `fd575d4`. For the shallow clone above, run `git fetch --unshallow --tags` before the [historical audit](experiment01/REPRODUCE.md). Git contains selected replays. Bulk raw traces remain local.
- Original contributions use [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license that excludes specified parties. Third-party code and robot geometry have separate terms. See [NOTICE](NOTICE) and [references](docs/references.md).
