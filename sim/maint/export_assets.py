"""Maintainer-only import. Never copies the ONNX file or full private contract."""
import argparse
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
ROOT = HERE.parent


def take(d, fields):
    return {k: d[k] for k in fields.split()}


def physical(c):
    a = c["training_physics"]["actuators"][0]
    names = c["runtime_joint_order"]
    ranges = {v["name"]: v for v in c["hardware_calibration"]["data"]["joints"]}
    fields = (
        "kt R error_gain_ratio armature friction_base friction_stribeck "
        "load_friction_external load_friction_motor load_friction_external_stribeck "
        "load_friction_motor_stribeck load_friction_external_quad load_friction_motor_quad "
        "dtheta_stribeck alpha friction_viscous"
    )
    return {
        "runtime_home_rad": c["runtime_home_rad"],
        "runtime_joint_order": names,
        "training_physics": {"actuators": [{
            "kp_fw": a["kp_fw"],
            "parameter_file": {"data": take(a["parameter_file"]["data"], fields)}
        }]},
        "hardware_calibration": {"data": {"joints": [
            take(ranges[n], "name min_rad max_rad") for n in names
        ]}},
        "model": {"bodies": [
            take(b, "name mass_kg inertia ipos iquat") for b in c["model"]["bodies"]
        ]},
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("robot", type=Path)
    cli.add_argument("contract", type=Path)
    args = cli.parse_args()
    lock = json.loads((ROOT / "assets.lock.json").read_bytes())
    src = args.contract.read_bytes()
    if hashlib.sha256(src).hexdigest() != lock["model/deployment-contract.json"]:
        raise ValueError("Wrong source contract")
    assets = {}
    for key, sha in lock.items():
        if not key.startswith("robot/"):
            continue
        path = args.robot / key.removeprefix("robot/")
        buf = path.read_bytes()
        if key.endswith(".xml"):
            buf = buf.replace(b"\r\n", b"\n")
        if hashlib.sha256(buf).hexdigest() != sha:
            raise ValueError(key)
        assets[key] = buf
    for key, buf in assets.items():
        dest = HERE / key
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(buf)
    p = json.dumps(physical(json.loads(src)), indent=2, allow_nan=False)
    (HERE / "physics.json").write_bytes((p + "\n").encode())
    print("Verified", len(assets), "robot assets and projected physics")


if __name__ == "__main__":
    main()
