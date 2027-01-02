"""Read-only replay of limp telemetry. Never applies these targets."""
import gzip, json, sys, math
from pathlib import Path
from . import zig_compare as z
from . import run as r
from sim.frozen_env import Controller
import ctypes as ct

z.init()
src=Path(sys.argv[1])
with gzip.open(src) as f:
    rows=list(map(json.loads,f))
frames=[x["data"] for x in rows if x["kind"]=="frame"]
bus=[x["data"] for x in rows if x.get("method")=="robot.busStatus"]
assert bus and all(x["torque_enabled"] is False and x["all_joints_fresh"] for x in bus)
n=len(frames)
np=r.np
home=np.array(r.lab.rt.physics["runtime_home_rad"])
order=r.lab.rt.physics["runtime_joint_order"]
def joints(x):return np.delete(np.asarray(x,float),9)
e=np.zeros((n,12))
e[:,0]=20*np.arange(1,n+1)
e[:,1]=np.arange(1,n+1)
e[:,2:4]=1
e[:,9]=31
log=np.zeros((n,10))
r.mod.setup(3,e.ctypes.data,log.ctypes.data,None,None,r.seat.duck_action,r.seat.brake_transfer,None)
r.mod.trial.argtypes=Controller._argtypes_
state=np.zeros(4096)
prev=np.zeros(14)
targets=[]
for x in frames:
    assert x["safety"]["limp"] and not any(x["move"]["requested"])
    q=joints(x["joints"])-home
    obs=np.r_[x["imu"]["gyro"],x["safety"]["gravity"],q,joints(x["velocities"]),prev,np.zeros(13)].astype("f").astype("d")
    u=np.zeros(14)
    rc=r.mod.trial(r.lab.rt.params.ctypes.data,state.ctypes.data,obs.ctypes.data_as(ct.POINTER(ct.c_double)),u.ctypes.data_as(ct.POINTER(ct.c_double)))
    if not rc:
        assert np.isfinite(u).all()
        targets.append(abs(u-q))
        prev=u.astype("f").astype("d")
tilt=[math.degrees(math.acos(-x["safety"]["gravity"][2])) for x in frames]
result=dict(sample_hash=r.sha(src.read_bytes()),frames=n,bus_samples=len(bus),all_off=True,
    max_tilt_deg=max(tilt),min_tilt_deg=min(tilt),applied_offline=len(targets),
    wait=int(sum(log[:,3]==1)),fault=int(sum(log[:,3]==2)),
    start_deg=dict(zip(order,np.degrees(abs(joints(frames[0]["joints"])-home)).tolist())),
    peak_error_deg=dict(zip(order,np.degrees(np.max(targets,axis=0)).tolist())) if targets else {})
print(result)
(r.D/"idle_result.json").write_text(json.dumps(result,indent=2)+"\n")
