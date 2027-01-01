"""Branch-specific stability screens. Parameters are independent of test identifiers."""

from .steady import choice


def second(
    k=1, b=0.64, cap=0.36, v=0.02, pose=("hold01", 35), model="sen11", start=0.205
):
    p = choice(k, pose, ("brake01", 117), model=model, beta=b)
    p[53:56] = v, 1.8, 0.22
    p[62] = cap
    p[63] = start
    # Bound speed spread during steady travel, especially at low commands.
    p[6:8] = 0.65, 0.095
    return p


def designs(name):
    if name == "landing":
        # Matched warm-up profiles, full command stop in arbitrary support phase.
        out = {}
        for model in ("sen11", "sen6"):
            for cap in (0.29, 0.39):
                for beta in (0.0, 0.45, 0.65, 0.78):
                    out[f"{model}-{cap}-{beta}"] = second(b=beta, cap=cap, model=model)
        for k in (1, 2, 3, 4):
            out[f"aux{k}"] = second(k=k, b=0.7)
        return out
    raise KeyError(name)
