"""Wall-clock resource trace for this challenge. Low-frequency OS sampling."""

import ctypes as ct
import json
import shutil
import subprocess
import time
from pathlib import Path

from .simulator import END


def clocks():
    a, b, c = (ct.c_ulonglong() for _ in range(3))
    if not ct.windll.kernel32.GetSystemTimes(ct.byref(a), ct.byref(b), ct.byref(c)):
        raise OSError
    return a.value, b.value + c.value


def sample():
    mem = (ct.c_ulonglong * 8)()
    mem[0] = ct.sizeof(mem)
    if not ct.windll.kernel32.GlobalMemoryStatusEx(ct.byref(mem)):
        raise OSError
    rec = {
        "epoch": time.time(),
        "avail_gib": round(mem[2] / 2**30, 2),
        "free_gib": round(shutil.disk_usage(".").free / 2**30, 2),
    }
    if shutil.which("nvidia-smi"):
        try:
            result = subprocess.run(
                [
                    "nvidia-smi",
                    "--query-gpu=utilization.gpu,temperature.gpu,power.draw,memory.used,clocks.current.sm",
                    "--format=csv,noheader,nounits",
                ],
                capture_output=True,
                timeout=5,
                creationflags=subprocess.CREATE_NO_WINDOW,
                check=True,
            )
            rec["gpu"] = result.stdout.decode().strip()
        except subprocess.SubprocessError as ex:
            rec["gpu"] = str(ex)
    return rec


def run():
    file = Path("runs/resources.jsonl")
    idle, total = clocks()
    with file.open("a") as f:
        while time.time() < END - 100 and not Path("runs/endmonitor").exists():
            rec = sample()
            a, b = clocks()
            if b > total:
                rec["cpu_percent"] = round(100 * (1 - (a - idle) / (b - total)), 1)
            idle, total = a, b
            f.write(json.dumps(rec) + "\n")
            f.flush()
            if f.tell() < 400:
                print(rec, flush=True)
            time.sleep(30)


if __name__ == "__main__":
    run()
