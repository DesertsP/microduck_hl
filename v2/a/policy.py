"""Pure-C route A. No external model, training set, or trace is needed."""
from pathlib import Path
import hashlib
import json

from terrain.bench import PKG, HERE

DIR=Path(__file__).parent

def impulse_source():
    """Historical A01 only."""
    return "\n".join(p.read_text(encoding="utf8") for p in (
        PKG/"controller.c", HERE/"feedback.h", DIR/"impulse.c"))

def archived(branch):
    """Assemble one fixed C source and verify it against the tested bytes."""
    if branch not in ("a47","a48","a59","a56","a63","a75","a76b"):raise ValueError(branch)
    from .brakelock import lock
    from .reversal import recovery
    from .moderate import law
    from .confirm import generate_confirm
    from .fused import controller
    from .defer import late
    from .latecue import guarded
    spec=json.loads((DIR/(branch+"_coeff.json")).read_text(encoding="utf8"))
    payload=(DIR/"balance1.bin").read_bytes()
    if hashlib.sha256(payload).hexdigest()!=spec["table_sha"]:
        raise ValueError("unexpected gain table")
    assembler={"a47":lock,"a48":recovery,"a59":law,"a56":generate_confirm,"a63":controller,"a75":late,"a76b":guarded}[branch]
    code=assembler(spec["coefficients"],payload)
    if hashlib.sha256(code.encode()).hexdigest()!=spec["source_sha"]:
        raise ValueError("controller source changed")
    return code

def source():
    """Use variants.json. Brake-only, after forward motion without a sharp turn."""
    return archived("a76b")

