"""Small, isolated stop study. One q09, unmodified scores, one process."""
from argparse import ArgumentParser
from contextlib import contextmanager
import ctypes as ct
from datetime import datetime, timezone
import gzip
import hashlib
import itertools
import json
from pathlib import Path
import time

import numpy as np

from experiment01.score import angles
from sim import native
from terrain import bench
from terrain.gate import require

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
START, N = 9656000, 16
FLOORS = ("wood", "mat", "patch")
COMMANDS = ("short14", "short30")
SUPPLY = ("native", "low", "sag", "both")
LOW = 7.15
SAG = .30
CLOCKS = ((0, 15), (0, 30), (20, 15), (20, 30))
COLUMNS = ("t", "tilt", "pitch_end", "pitch_start", "pitch_sensed", "pitch_unfiltered",
           "gyro_y", "left_n", "right_n", "x", "y", "target_step_rad", "read", "V", "clamped")
FIELDS = ("seed", "kind", "task", "imu", "lag", "supply", "median3", "hold")


def grid():
    for machine, floor in itertools.product(range(START, START + N), FLOORS):
        for task in COMMANDS:
            for imu, lag in CLOCKS:
                for power in SUPPLY if task == "short14" else ("native",):
                    yield machine, floor, task, imu, lag, power, False, False
        for lag in (15, 30):
            yield machine, floor, "short14", 0, lag, "native", True, False
        for imu, lag in ((0, 15), (20, 30)):
            yield machine, floor, "short14", imu, lag, "native", False, True


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def dumps(d):
    return (json.dumps(d, allow_nan=False, sort_keys=True, separators=(",", ":")) + "\n").encode()


def instrument():
    src = bench.source()

    def sub(old, new):
        nonlocal src
        require(src.count(old) == 1, "engine source drift: " + old)
        src = src.replace(old, new)

    sub("static void dynamics(", """
static double *observed;
static int history_filter, sample_slot;
API void record_inputs(double *data, int active) { observed=data; history_filter=active; }
static double median_three(double a, double b, double c) {
  if(a>b){double u=a;a=b;b=u;}
  if(c<a)return a;
  return c>b?b:c;
}
static void dynamics(""")
    sub("double vin=c->voltage-c->drop*sum;",
        "double vin=c->voltage-c->drop*sum; observed[sample_slot]=vin;")
    sub("dynamics(m,d,c,goal);", "sample_slot=t*10+6+k; dynamics(m,d,c,goal);")
    sub("stop=-1;", "stop=-1; double older[6]={0};")
    sub("memcpy(prior,s,sizeof(s));", """
    for(i=0;i<6;i++){
      observed[t*10+i]=(double)(float)s[i];
      if(history_filter && t>=2)
        obs[i]=(double)(float)median_three(s[i],prior[i],older[i]);
      older[i]=prior[i];
    }
    memcpy(prior,s,sizeof(s));""")
    return src


@contextmanager
def engines(src):
    """Keep the build cache inside this project subdirectory."""
    previous_source = bench.source
    old_build, old_compile = native.build, bench.compile_text

    def local(fn):
        def wrapped(*args, **kwargs):
            previous = native.HERE
            try:
                native.HERE = HERE
                return fn(*args, **kwargs)
            finally:
                native.HERE = previous
        return wrapped
    try:
        native.build = local(old_build)
        bench.compile_text = local(old_compile)
        baseline = bench.Bench(adaptive=False)
        bench.source = lambda: src
        probe = bench.Bench(adaptive=False)
        bench.source = previous_source
        yield baseline, Probe(probe)
    finally:
        native.build = old_build
        bench.compile_text = old_compile
        bench.source = previous_source


class Probe:
    def __init__(self, lab):
        self.lab = lab
        self.log = np.empty((350, 10), dtype=np.float64)
        lib = lab.sim.lib
        lib.record_inputs.argtypes = (ct.c_void_p, ct.c_int)
        lib.record_inputs.restype = None
        # Inject a missing read through the existing event channel. The simulator
        # skips both controller update and write, but keeps the actuator queue.
        setter = lib.set_lab
        def set_lab(surface, events, zero, aux):
            if self.hold:
                ct.cast(events, ct.POINTER(ct.c_double))[250] = 1.
            setter(surface, events, zero, aux)
        lib.set_lab = set_lab
        original = lab.sim.reset
        def reset(*args, **kwargs):
            c = original(*args, **kwargs)
            require(c.ticks == 4, "5 ms substep required")
            m, d = lab.sim.m, lab.sim.d
            # Fingerprint all registered machine settings before the explicit overrides.
            self.config = sha(bytes(c) + b"".join(x.tobytes() for x in (
                d.qpos, d.qvel, m.body_mass, m.body_inertia, m.body_ipos, m.dof_armature,
                m.geom_pos, m.jnt_range, m.dof_frictionloss)))
            self.native = dict(native_lag=int(5*c.lag), native_imu=int(20*c.imu_lag),
                               native_V=c.voltage, native_drop=c.drop)
            if self.override is not None:
                imu, lag, power = self.override
                c.imu_lag = imu // 20
                c.lag = lag // 5
                if power in ("low", "both"):
                    c.voltage = LOW
                if power in ("sag", "both"):
                    c.drop = SAG
            require(not self.median or c.imu_lag == 0, "do not stack observation delays")
            return c
        lab.sim.reset = reset

    def run(self, seed, kind, task, imu=None, lag=None, power="native", median=False, hold=False):
        self.override = None if imu is None else (imu, lag, power)
        self.median, self.hold = median, hold
        self.log.fill(np.nan)
        self.lab.sim.lib.record_inputs(self.log.ctypes.data, int(median))
        row, y, aux = self.lab.run(seed, task, kind, actor="code", trace=True)
        n = row["ticks"]
        valid = y[:n]
        channels = self.log[:n]
        c = self.lab.sim.c
        require(np.isfinite(channels).all() and row["drops"] == int(hold and n > 250), "timing")
        obs = channels[:, :6].copy()
        if median:
            obs[2:] = np.median(np.stack((obs[:-2], obs[1:-1], obs[2:])), axis=0)
        elif c.imu_lag:
            obs[1:] = channels[:-1, :6]
        require(np.array_equal(valid[:, 16:22], obs), "input reconstruction")
        require(np.all(valid[50:250, 94] > 0) and not valid[250:, 94].any(), "command timing")
        if row["drops"]:
            require(np.array_equal(valid[250, 50:92], valid[249, 50:92]), "hold did not preserve action")
        return row, y, aux

    def measured(self, cfg):
        row, y, _ = self.run(*cfg)
        n = row["ticks"]
        valid = y[:n]
        raw = self.log[:n]
        v = raw[:, 6:]
        delivered = np.maximum(v, 7.)
        hold = self.hold and n > 250
        c = self.lab.sim.c
        row.update(self.native)
        row.update(supply=cfg[5], median3=cfg[6], hold=cfg[7], config_sha256=self.config,
                   prefix250=sha(y[:250].tobytes()), vel_lag_ms=int(c.vel_lag*20),
                   voltage=float(c.voltage), drop=float(c.drop), hold_frame=250 if hold else None,
                   raw_voltage_min=float(v.min()), voltage_min=float(delivered.min()),
                   voltage_mean=float(delivered.mean()), clamped=int((v < 7).sum()), substeps=int(v.size))
        require(tuple(row[k] for k in FIELDS) == cfg, "wrong settings")
        if n <= 249:
            return row, np.empty((0, len(COLUMNS)))
        w, x, r, z = valid[:, 3:7].T
        pitch = np.degrees(np.arctan2(2*(w*r - x*z), 1 - 2*(x*x + r*r)))
        tilt, _ = angles(valid)
        sensed = np.degrees(np.arctan2(valid[:, 19], -valid[:, 21]))
        fresh = np.degrees(np.arctan2(raw[:, 3], -raw[:, 5]))
        ticks = np.arange(n)
        steps = np.r_[0., abs(np.diff(valid[:, 64:78], axis=0)).max(axis=1)]
        # Both sensed and raw are logged even on a dropped read. The read flag
        # determines visibility to q09. Pose at tick t is after physical step t.
        series = np.column_stack((ticks, tilt, pitch, np.r_[0., pitch[:-1]], sensed, fresh, valid[:, 17],
                                  valid[:, 7:9], valid[:, :2], steps, ticks != (250 if hold else -1),
                                  delivered.mean(axis=1), (v < 7).sum(axis=1)))
        require(series.shape == (n, len(COLUMNS)), "trace width")
        return row, series[249:]


def parity(baseline, probe):
    rows = []
    for s, kind, t in itertools.product(range(START, START+4), FLOORS, COMMANDS):
        a, x, u = baseline.run(s, t, kind, actor="code", trace=True)
        b, y, v = probe.run(s, kind, t)
        require(a == b and np.array_equal(x, y) and np.array_equal(u, v), f"parity {s} {t} {kind}")
        rows.append(dict(seed=s, task=t, kind=kind, ticks=a["ticks"], original=a["trajectory"],
                         diagnostic=b["trajectory"], aux=sha(u.tobytes())))
    return rows


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    require(not args.out.exists(), "new directory required")
    jobs = list(grid())
    require(len(set(jobs)) == len(jobs) == 1152, "grid")
    started = time.perf_counter()
    original = bench.source()
    source = instrument()
    scripts = ("v2/reversal/run.py", "terrain/bench.py", "terrain/contact.py", "sim/frozen_env.py",
               "experiment01/engine.c", "experiment01/score.py", "sim/native.py")
    design = dict(stage="development", start=datetime.now(timezone.utc).isoformat(),
                  workers=1, q09=native.verify()[1]["sha256"], source_sha256=sha(source.encode()),
                  original_sha256=sha(original.encode()), columns=COLUMNS, fields=FIELDS, jobs=jobs,
                  files={k: sha((ROOT / k).read_bytes()) for k in scripts},
                  low_voltage=LOW, high_sag=SAG, clamp=7., control_ms=20, physics_ms=5,
                  platform=[native.platform.system(), native.platform.python_version(),
                            np.__version__, native.mj.__version__])
    args.out.mkdir(exist_ok=False, parents=True)
    def put(name, d):
        with (args.out/name).open("xb") as f:
            f.write(dumps(d))
    put("design.json", design)
    with engines(source) as (baseline, probe):
        parity_rows = parity(baseline, probe)
        put("parity.json", parity_rows)
        print("Parity before study:", len(parity_rows), "exact pairs", flush=True)
        signatures = {}
        prefixes = {}
        rows_hash = hashlib.sha256()
        trace_hash = hashlib.sha256()
        with ((args.out/"stats.jsonl.gz").open("xb") as sink1,
              (args.out/"post.bin.gz").open("xb") as sink2,
              gzip.GzipFile(filename="", mode="wb", fileobj=sink1, mtime=0, compresslevel=4) as records,
              gzip.GzipFile(filename="", mode="wb", fileobj=sink2, mtime=0, compresslevel=4) as post):
            for i, job in enumerate(jobs, 1):
                row, trace = probe.measured(job)
                require(signatures.setdefault(job[0], row["config_sha256"]) == row["config_sha256"],
                        "pre-override machine mismatch")
                if job[-1]:
                    require(row["prefix250"] == prefixes[(*job[:-1], False)], "packet changed pre-stop state")
                prefixes[job] = row["prefix250"]
                raw = dumps(row)
                series = np.ascontiguousarray(trace, dtype="<f8").tobytes()
                records.write(raw)
                post.write(series)
                rows_hash.update(raw)
                trace_hash.update(series)
                if i % 96 == 0:
                    print(i, "of", len(jobs), round(time.perf_counter()-started, 1), "s", flush=True)
    files = {f.name: sha(f.read_bytes()) for f in args.out.iterdir() if f.is_file()}
    end = dict(files=files, records_sha256=rows_hash.hexdigest(), post_sha256=trace_hash.hexdigest(),
               elapsed_s=time.perf_counter()-started, cases=len(jobs), parity_pairs=len(parity_rows))
    put("complete.json", end)
    print("Completed", end["cases"], "cases", round(end["elapsed_s"], 1), "s")


if __name__ == "__main__":
    main()
