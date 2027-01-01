# Microduck HL · HD1910

A CPU-only MuJoCo experiment in heuristic bipedal locomotion. The frozen policy is [C](night01/release/night01_main/controller.c) plus a [parameter table](night01/release/night01_main/manifest.json). It runs at 50 Hz with 61 input values and 14 joint targets. Its offline development included queries to a reference walk policy. The default simulation requires no neural network, physical robot, controller service or external model directory.

[中文](README.md) · [Evaluation](night01/REPORT.md) · [Iteration log](night01/OPTIMIZATION_LOG.md) · [LLM disclosure](docs/LLM_USAGE.md) · [License](LICENSE)

## Reproduce a walk

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/). This repository is private. Use an account with read access. From a terminal:

```sh
git clone --depth 1 https://github.com/DesertsP/microduck_hl.git
cd microduck_hl
uv run --project repro --locked python -m repro --require-pass
```

The first run installs pinned dependencies, checks the robot and controller files and compiles the C sources. Windows x64 is the reference platform. The default headless trial runs 350 control ticks, with 4 seconds of forward command between initial standing and a stop. Expect about 0.50 m of travel and 13 mm of braking displacement on the nominal machine. These are measurements of one deterministic scenario.

```sh
uv run --project repro --locked python -m repro --task blend --view
uv run --project repro --locked python -m repro --task long --speed 0.16 --seed 73 --family 3
uv run --project repro --locked python -m repro --case r004852
uv run --project repro --locked python -m repro.check --extended --exact
```

The viewer needs a local desktop. It displays the computed poses in memory. The third command re-simulates a recorded fall. A failed action can be an exact reproduction. The final command compares 11 fresh trajectories and their verdicts against the archive. On Ubuntu 24.04 under WSL the nominal simulation ran successfully, but only 9 of 11 verdicts matched the Windows evidence. Neither of the two historical falls was reproduced on Linux. Floating point differences can change results across platforms. Use the Windows reference environment for exact comparison. See [simulation details](repro/README.md) and [historical audit](night01/REPRODUCE.md).

The runner covers standing, straight walking, randomized starts and stops and 14 directional tasks. To run a paired comparison with your own authorized original model, add `--extra baseline` before `python` and `--model /path/to/policy.onnx` after `-m repro`. Only the recorded model hash is accepted. The original network is not included.

## Result and limits

The frozen controller passed 3,072 short trials and fell in 9 of 7,168 core trials. The two velstand profiles had zero falls across those core trials but failed other criteria. The [later intervention](night01/RESCUE.md) did not justify replacing the frozen controller. Simulation results do not establish real-world readiness. No autonomous hardware test or hardware success rate is claimed for this version.

[MITNC-1.0](LICENSE) applies to original contributions. It excludes specified parties and is source-available. [Separate terms](NOTICE) apply to the robot geometry and upstream code. The reference ONNX, full deployment software and local bulk traces are excluded from the standalone package.
