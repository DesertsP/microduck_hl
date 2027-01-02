# Microduck-HL · Pure Fusion Edition

[中文](README.md) · **English**　|　[Hardware](#hardware-progress) · [Benchmarks](#fusion-simulation--hardware-results) · [Quick start](#quick-start) · [Architecture](#repository-architecture) · [Docs](docs/INDEX.md)

**Direct, readable, verifiable pure-C code that makes a bipedal robot walk, resist pushes, sit/stand, and recover from falls.** Inspired by Jiayi Weng’s [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/), Microduck-HL targets the 820 g Microduck (HD1910) at 50 Hz across 14 joints with **zero neural networks, zero ONNX, and zero runtime inference dependencies**.

This repository now runs on a streamlined **Pure Fusion architecture (`policies/fusion_v1` + `policies/supervisor`)**, combining walking, push recovery, protective fall handling, four-way get-up, sit-to-stand handoff, source-agnostic real-time command supervision (`m02`), and late-rise pitch damping (`m03`). The legacy first-round `night01_main` policy, `real/q09` service, and 15 historical study folders are preserved read-only under [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102) and [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102).

## Hardware progress

[![Microduck getting up and walking on a padded mat](docs/hardware/microduck.webp)](docs/hardware/microduck.mp4)

[▶ Watch with sound (39 seconds)](docs/hardware/microduck.mp4)

## Fusion simulation & hardware results

### 1. Fusion blind offline benchmark (Code Policy vs NN Policy)

Matched-condition simulation against the original RL policy ([Fusion report](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/REPORT.md) · [synced replay](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/fusion/replay.html)):

| Simulation metric | Trials per policy | Fusion Code Policy | NN Policy |
|---|---:|---:|---:|
| Move under pushes, fall rate | 27,216 | **23.96%** | 29.73% |
| Rise from identical lying poses, success & median time | 252 | **100%** · 1.41 s | 99.60% · 1.38 s |
| Resume walking/turning after a fall, success rate | 717 | **87.87%** | 55.93% |
| 24-second end-to-end tasks, completion rate | 4,032 | **83.58%** | 67.93% |

### 2. Real-time command supervisor (`m02`) & rise pitch damping (`m03`)

[policies/supervisor/](policies/supervisor/) wraps the frozen `fusion_v1` controller with a source-agnostic 100 ms command lease, deadzone/re-arming safety, sit-to-stand and recovery handoff (`m02`), and 95 ms lookahead rise pitch damping (`m03`). Key paired results using the board-matched Zig CC toolchain ([BOARD.md](real/reports/BOARD.md), [BRAKE.md](real/reports/BRAKE.md)):

| Suite | Metric | ONNX | Frozen Fusion | Fusion m02 | Fusion m03 |
|---|---|---:|---:|---:|---:|
| Routine command supervision (960 trials · Zig CC) | Pass / Falls / Limit clips | 821 / 3 / 178 | 361 / 0 / 0 | **857 / 0 / 0** | — |
| Strong-push recovery (128 trials · 0.80 N·s · Zig CC) | Clean pass / Falls / Hard fails | 22 / 106 / 0 | 25 / 75 / 1 | **46 / 82 / 0** | — |
| Rise damping holdout (512 pairs · 0.92 N·s) | Final pass / Repeat falls | 509 / 52 | 510 / 47 | 510 / 47 | **512 / 44** |
| Rise damping holdout dynamics (500 rises) | Mean 1.4 s back-tilt / 2 s travel | — / 67.2 mm | — | 16.6° / 88.4 mm | **13.2° / 79.2 mm** |
| Release-to-stop regression (64 pairs) | Pass (bit-identical to m02) | 64 / 64 | 0 / 64 | 64 / 64 | **64 / 64** |

- **ARM64 target board replay (`duck-6376`)**: Across `10,450` frames, zero control-state mismatches, max output diff **`4.45×10⁻¹⁶ rad`** (threshold `10⁻⁶ rad`), and all `285` revoke-fault frames matched exactly. Python+C step latency: median **`0.132 ms`**, P99 **`0.361 ms`**, max `3.790 ms` (all `< 20 ms`, [BOARD.md](real/reports/BOARD.md)).
- **Hardware field trials (`duck-6376`)**: Two ~300 s `m01` sessions (`15,001` / `15,000` frames) recorded median motion tilt `2.88° / 2.94°` and `100%` complete bus snapshots. Comparing `m02` (`15,000` frames) against `m03` (`5,158` frames, cut short by battery detachment) on complete 2 s zero-command rise windows, mean initial 0.4 s back-tilt peak dropped from **`16.40°`** (5 windows, 3/5 repeat falls) to **`10.04°`** (2 windows, 1/2 repeat falls). Sample count is small and unpaired, and secondary instability remained; see [FIELD.md](real/reports/FIELD.md) and [field_compare.py](real/field_compare.py).

## Quick start

Install [Git](https://git-scm.com/downloads) and [uv](https://docs.astral.sh/uv/getting-started/installation/), then run from the repository root. Every default command is **CPU-only with zero ONNX, hardware, or private credentials**:

```sh
# 1. Install locked dependencies (MuJoCo, C compiler, tests, optional video tools)
uv sync --group dev --extra video

# 2. Pure-stdlib verification of frozen Fusion hashes and repository hygiene
python -I -B -S policies/verify.py --list
python -I -B -S tests/repo_hygiene.py

# 3. Run the default Fusion m03 walk simulation (prints JSON; exits non-zero on failure)
uv run python -m sim --require-pass

# 4. Replay rollouts in the MuJoCo 3D viewer (soft-mat push recovery, sit-to-stand, reverse)
uv run python -m sim --task rise --surface mat --view
uv run python -m sim --task seat --view
uv run python -m sim --task reverse --surface wood --view

# 5. Pure-C closed-loop regression (all 13 task families × frozen/m02 + m03 smoke; --exact checks SHA-256)
uv run python -m sim.check --extended --exact
```

See [sim/README.md](sim/README.md) and [docs/REPRODUCE.md](docs/REPRODUCE.md) for all tasks, video export, and optional private ONNX/Q12 four-way checks.

## Repository architecture

Six domain-owned engineering directories plus `third_party/`, with a strict acyclic dependency graph and **zero cross-imports between `sim/` and `real/`**:

```text
policies/     100% stdlib · Frozen Fusion v1 policy (walk/sit/constants) + source-agnostic C11 supervisor
sim/          Offline MuJoCo simulator, frozen C engine (engine.c), terrain/contact/supervisor bench & rendering
real/         100% stdlib · Fusion m02/m03 robotd source overlay builder, field telemetry replay & reports
benchmarks/   Compact compressed ground-truth snapshots (m02 closed-loop, m03 rise damping, field windows)
tests/        pytest regression suite + pure-stdlib repository hygiene audit
docs/         Architecture, reproduction, principles, sim2real boundaries & hardware video
third_party/  BAM-LICENSE.txt (cited verbatim by frozen sim/engine/engine.c)
```

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [policies/README.md](policies/README.md) for C11 ABI details and dependency boundaries.

## Docs, archives & license

- **Active docs**: [Documentation index](docs/INDEX.md) · [Architecture](docs/ARCHITECTURE.md) · [Reproduction](docs/REPRODUCE.md) · [Principles](docs/PRINCIPLES.md) · [Sim2Real](docs/sim2real.md) · [Hardware tools](real/README.md)
- **Read-only archives**:
  - Dual-policy layout (`night01_main`, `real/q09`, 148 skill/recovery checks & legacy GIFs): [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102)
  - All 15 historical study folders & dashboards (6,736 files / 2.46 GB): [`archive/research-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/research-20270102)
- **License**: Original material uses [MIT + NO CLAUDE (MITNC-1.0)](LICENSE), a source-available license with a named exclusion. Third-party code and robot meshes retain their upstream licenses; see [NOTICE](NOTICE) and [references](docs/references.md).
