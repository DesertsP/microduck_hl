"""Read-only audit and isolated baseline evaluation, never part of a controller."""

import hashlib
import json

import numpy as np
import onnxruntime as ort

from .simulator import HERE

ROOT = HERE.parents[1] / "microduck_first_trial" / "runtime69"
PREFIX = {
    "sitstand": "1c94934c",
    "walk": "1cbf8730",
    "kick_left": "ee0376c9",
    "kick_right": "67ad09d8",
}
DURATION = {
    "sitstand": 200,
    "ground_pick": 140,
    "kick_left": 25,
    "kick_right": 25,
    "crouch": 175,
    "roulade": 50,
    "idle_chest": 200,
    "hop_stable": 60,
}


def folder(name):
    if name in PREFIX:
        (p,) = (ROOT / "packaging" / "models").glob(PREFIX[name] + "*")
        return p
    if name == "crouch":
        return ROOT / "packaging/roller/crouch"
    if name in ("ground_pick", "roulade"):
        return ROOT / "policies" / name
    raise KeyError(name)


def audit(name):
    path = folder(name)
    info = json.loads((path / "manifest.json").read_bytes())
    contract = json.loads((path / "deployment-contract.json").read_bytes())
    digest = hashlib.sha256((path / "policy.onnx").read_bytes()).hexdigest()
    assert info["onnx_sha256"] == digest and info["task"] == contract["task"]
    assert contract["input_dim"] == 61 and contract["output_dim"] == 14
    if name != "sitstand":
        assert info["name"] == ("velstand" if name == "walk" else name)
        if name != "walk":
            assert round(50 * info["duration_s"]) == DURATION[name]
        a = contract["runtime_joint_order"]
        walk = json.loads((folder("walk") / "deployment-contract.json").read_bytes())
        assert a == walk["runtime_joint_order"]
        np.testing.assert_array_equal(
            contract["runtime_home_rad"], walk["runtime_home_rad"]
        )
    return {
        "path": str(path.relative_to(ROOT)).replace(chr(92), "/"),
        "sha256": digest,
        "task": info["task"],
        "manifest_name": info.get("name"),
        "command": info.get("command"),
        "settings": contract.get("required_policy_settings"),
        "skill": contract.get("required_skill_settings"),
        "deployment_verified": contract["deployment_verified"],
        "ticks": DURATION.get(name),
        "hashes": {
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in path.glob("*.json")
        },
    }


def model(name):
    audit(name)
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.inter_op_num_threads = 1
    m = ort.InferenceSession(
        (folder(name) / "policy.onnx").read_bytes(),
        opts,
        providers=["CPUExecutionProvider"],
    )
    (inp,) = m.get_inputs()
    (out,) = m.get_outputs()
    assert inp.type == out.type == "tensor(float)"
    assert inp.shape[1] == 61 and out.shape[1] == 14
    return lambda x: m.run([out.name], {inp.name: x[None]})[0][0]


if __name__ == "__main__":
    result = {}
    for name in [*PREFIX, "ground_pick", "roulade", "crouch"]:
        fn = model(name)
        assert np.isfinite(fn(np.zeros(61, dtype="f"))).all()
        result[name] = audit(name)
    with (HERE / "evidence" / "skills.json").open("x", encoding="utf8") as f:
        json.dump(result, f, indent=1)
