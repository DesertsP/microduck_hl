"""Compose the frozen walking and sit-to-stand callbacks in separate DLLs."""
from pathlib import Path
from unittest.mock import patch
from v2.regress import harness as host
from sim import native

HERE = Path(__file__).resolve().parent


def walk(min_velocity, speed):
    base = (native.PKG / "controller.c").read_text("utf8")
    gains = f"\n#define RR_MIN ({min_velocity})\n#define RR_SPEED ({speed})\n"
    return base + gains + (HERE / "estimator.h").read_text() + (HERE / "walk.c").read_text()


def source(gains):
    names = ("HIP", "KNEE", "ANKLE", "LIMIT")
    prefix = "".join(f"#define RR_{name} ({float(x)})\n"
                     for name, x in zip(names, gains, strict=True))
    orig = host.bridge_source()
    marker = "static int assist("
    if orig.count(marker) != 1 or orig.count("status=assist(") != 1:
        raise ValueError("unexpected R01 host")
    body = prefix + (HERE / "rise.c").read_text() + "\n"
    return orig.replace(marker, body + marker).replace("status=assist(", "status=recover(")


def make(gains, controller):
    with patch.object(host, "bridge_source", lambda: source(gains)):
        return host.Harness(controller, [0] * 12)
