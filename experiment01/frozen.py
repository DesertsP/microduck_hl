"""Assemble a single immutable controller. Only the offline assembler imports research modules."""

import ctypes as ct
import hashlib
import json
from pathlib import Path

import numpy as np

from .build import compile_c

HERE = Path(__file__).resolve().parent
SLOTS = (
    "sitstand",
    "crouch",
    "idle_chest",
    "ground_pick",
    "kick_left",
    "kick_right",
    "hop_stable",
    "roulade",
)


def digest(f):
    with f.open("rb") as h:
        return hashlib.file_digest(h, "sha256").hexdigest()


def source(composite=False, reserve_mrad=0, braking=0, extend=False):
    from . import catch, unified, vector

    base = catch.source()
    assert base.count(unified.source()) == 1
    if composite:
        from . import composition

        steering = composition.source()
    else:
        steering = vector.source()
    if braking:
        from . import coast

        steering = coast.source(steering)
        if braking >= 24:
            from . import pulse

            steering = pulse.inject(steering)
    a = base.replace(unified.source(), steering)
    if extend:
        from . import kick_exit

        a = kick_exit.inject(a)
    key = "    int result=detect(s,o,flags);"
    assert a.count(key) == 1
    a = a.replace(
        key,
        """    if(s[900]>0.)return lockout(s,19);
    s[900]=-1.;
"""
        + key,
    )
    text = a + "\n" + (HERE / "action_api.h").read_text() + "\n"
    if reserve_mrad:
        from . import reserve

        return reserve.inject(text, reserve_mrad)
    return text


def assemble(
    walk, back, skills, idle=None, reserve_mrad=0, braking=0, regulator="orig", extend=0
):
    from . import catch, motion_tune, unified, vector

    if braking:
        from . import coast

        p = coast.choose(walk, braking, regulator)
    elif "+" in walk:
        from . import composition

        p = composition.choose(walk)
    else:
        p = vector.choose(walk)
    if idle:
        q = motion_tune.choose(walk.split(":")[0], back, idle)
        for k in map(int, p[:2]):
            p[k + 64 : k + 91] = q[k + 64 : k + 91]
    p[8:400] = unified.recovery(back)
    aux = []
    for name in SLOTS:
        label = skills[name]
        if label.startswith(("jump05", "jump06")):
            from . import jump_gain as j

            d, g = label.split("_")
            a = j.params(j.up.hist(d, int(g)), j.up.base())
        elif label.startswith("warmkick"):
            from . import warm_strike

            a = warm_strike.load(name, label)
        elif label.startswith("ball"):
            from . import ball_follow

            a = ball_follow.load(name, label)
        else:
            a = catch.params(name, label)
        if name.startswith("kick") and extend:
            from . import kick_exit

            kick_exit.params(a, extend)
        aux.append(a)
    d = len(p)
    offsets = d + len(aux) + np.cumsum([0] + list(map(len, aux[:-1])))
    data = np.concatenate([p, offsets, *aux]).astype("<f8")
    data[4:8] = len(data), d, 1910001.0, 1.0
    assert np.isfinite(data).all()
    return data


def directory(key):
    if not key.replace("_", "").replace("-", "").isalnum() or "vault" in key:
        raise ValueError(key)
    return HERE / "release" / key


def save(key, spec, root=None):
    target = directory(key) if root is None else Path(root)
    text = source(
        "+" in spec["walk"],
        spec.get("reserve_mrad", 0),
        spec.get("braking", 0),
        spec.get("extend", 0)
        or any(k.startswith("warmkick") for k in spec["skills"].values()),
    )
    data = assemble(**spec)
    target.mkdir(exist_ok=False, parents=True)
    (target / "controller.c").write_text(text, encoding="ascii", newline="\n")
    data.tofile(target / "constants.bin")
    meta = {
        "id": key,
        "spec": spec,
        "slots": list(SLOTS),
        "format": "float64-le",
        "doubles": len(data),
        "sha256": {
            name: digest(target / name) for name in ("controller.c", "constants.bin")
        },
    }
    (target / "manifest.json").write_text(
        json.dumps(meta, indent=2) + "\n", encoding="utf8"
    )
    return meta


def open_package(path):
    meta = json.loads((path / "manifest.json").read_bytes())
    assert list(SLOTS) == meta["slots"]
    for name in ("controller.c", "constants.bin"):
        if digest(path / name) != meta["sha256"][name]:
            raise ValueError("release digest: " + name)
    data = np.fromfile(path / "constants.bin", dtype="<f8")
    if len(data) != meta["doubles"]:
        raise ValueError("release length")
    lib = ct.CDLL(str(compile_c(path / "controller.c")))
    lib.duck_check.argtypes = (ct.c_void_p, ct.c_int)
    if not lib.duck_check(data.ctypes.data, len(data)):
        raise ValueError("release layout")
    data.flags.writeable = False
    return lib, data


def load(key):
    lib, data = open_package(directory(key))
    return lib.control, data


def test_library(path):
    from .direction import library

    code = (path / "controller.c").read_text(encoding="ascii")
    return library(
        code + "\n" + (HERE / "fixture.h").read_text(encoding="ascii"), "trial"
    )


def slot_args(data, name):
    index = 9 if name == "from_seated" else SLOTS.index(name) + 1
    p = data.copy()
    p[3] = index
    return p
