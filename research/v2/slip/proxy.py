"""Verify the nominal 10-axis kinematic readout using static Jacobians, no integration."""
import ctypes as ct
from functools import lru_cache
import json

import numpy as np
from terrain import bench
from .replay import local_build
from .source import HERE, ROOT, require


@lru_cache(maxsize=1)
def dll():
    src = (HERE / "proxy.h").read_text(encoding="utf8") + """
#ifdef _WIN32
__declspec(dllexport)
#endif
void observe_feet(const double *o,double *out,int n){
    for(int i=0;i<n;i++){
        slip_proxy(o+i*48,out+i*5);
        out[i*5+4]=slip_warnings(o+i*48,out+i*5);
    }
}
"""
    with local_build():
        lib = ct.CDLL(str(bench.compile_text("observe_feet", src)))
    lib.observe_feet.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_int]
    lib.observe_feet.restype = None
    return lib


def proxy(o):
    o = np.ascontiguousarray(o, dtype=np.float64)
    require(o.shape == (len(o), 48), "48 available input channels")
    out = np.empty((len(o), 5))
    dll().observe_feet(o.ctypes.data, out.ctypes.data, len(o))
    return out


def static_test():
    import mujoco as mj
    model = mj.MjModel.from_xml_path(str(ROOT / "sim/robot/scene_walk_backlash.xml"))
    data = mj.MjData(model)
    actual = []
    home = np.array(json.loads((ROOT / "sim/physics.json").read_bytes())["runtime_home_rad"])
    inputs = np.random.default_rng(44321).normal(size=(128, 48))
    inputs[:, 6:20] *= .28
    inputs[:, 20:34] *= 4.
    inputs[:, 34:48] *= .33
    centers = [model.geom(name + "_foot_collision").id for name in ("left", "right")]

    def relative(q):
        data.qpos[7::2] = home + q
        mj.mj_fwdPosition(model, data)
        return data.geom_xpos[centers[0]] - data.geom_xpos[centers[1]]

    for o in inputs:
        target = relative(o[34:48])
        pos = relative(o[6:20])
        data.qvel[3:6] = o[:3]
        data.qvel[6::2] = o[20:34]
        vel = np.zeros(3)
        for sign, geom in zip((1., -1.), centers):
            jac = np.zeros((3, model.nv))
            mj.mj_jacGeom(model, data, jac, None, geom)
            vel += sign * jac @ data.qvel
        norm = np.linalg.norm(o[3:6])
        up = -o[3:6] / (norm if norm >= .5 else 1.)
        def horizontal(v):
            return np.sqrt(max(0., v @ v - (v @ up) ** 2))
        actual.append([horizontal(vel), up @ pos, up @ vel, horizontal(target-pos)])
    errors = np.max(abs(proxy(inputs)[:, :4] - actual), axis=0)
    require(errors.max() < 1e-6, f"kinematic mismatch {errors}")
    return errors


if __name__ == "__main__":
    print(static_test())
