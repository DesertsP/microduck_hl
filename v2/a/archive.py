"""Recoverable development ledger, never including wood/mat held-out records."""
from .runner import *
from datetime import datetime, timezone
import csv
import functools

ROOT=Path(__file__).parent
ARCH=ROOT/"evidence"
PURPOSE={
  'a01':'signed forecast with single affine gains',
  'a02':'offline intervention timing probe with ONNX',
  'a03':'offline expert shift and samples for fitting',
  'a04':'quadratic feedback',
  'a05':'local gain scheduling',
  'a06':'moving and braking trigger ablation',
  'a07':'forward gating and heading compensation',
  'a08':'forward gating on separate development machines',

  'a09':'offline ONNX braking correction',
  'a10':'offline ONNX braking correction on X01',
  'a11':'forward thrust adjustment',
  'a12':'forward thrust adjustment on X01',
  'a13':'steering augmentation and local feedback',
  'a14':'steering augmentation and local feedback on X01',
  'a15':'positive braking thresholds',
  'a16':'positive braking thresholds on X01',
  'a17':'motion authority and steering scale',
  'a18':'motion authority and steering scale on X01',
  'a19b':'motion pivot diagnostic and matched triples',
  'a20':'stress holdover and wood false alarms on X02',
  'x02':'pressure panel baseline',
  'x03':'q09 256 machine development baseline',
  'x04':'X02 elevated-risk q09 sensor histories',
  'x05':'160 fresh machines including imbalances and packet loss',
  'a21':'motion forecast on train',
  'a22':'motion forecast on X01',
  'a23':'motion forecast on X04',
  'a24':'brake forecast on train',
  'a25':'brake forecast on X01',
  'a26':'brake forecast on X04',
  'a27':'earlier motion forecast on train',
  'a28':'earlier motion forecast on X01',
  'a29':'earlier motion forecast on X04',
  'a30':'earlier braking forecast on train',
  'a31':'earlier braking forecast on X01',
  'a32':'earlier braking forecast on X04',
  'a33':'response timing and continuous slide telemetry X01',
  'a34':'response timing and continuous slide telemetry X03',
  'a35':'early forecast closed loop X03',
  'a36':'early forecast closed loop X05',
  'a37':'differential swing damping on hard and near-slide cases',
  'a38':'gate by first cue posture and angular velocity',
  'a39':'braking based on low-speed torso trend',
  'a40':'measured neutral handoff after motion rescue',
  'a41':'closed-loop expert sample refresh and gain audit',
  'a42':'risk-based speed correction and step at stop',
  'a43':'limited action-time projection of pitch and joints',
  'a44':'negative rate and reversal forecast at braking',
  'a45':'downward crossing after peak pitch at braking',
  'a46':'speed-conditioned cue and rearm when quiet',
  'a47':'single conservative reversal admission per straight stop',
  'a48':'crest and rate window on braking',
  'a49':'A47 v05 independent new development set full paired runs',
  'a50':'A47 v05 new development stress set full paired runs',
  'a51':'combined first crest and reversal admission',
  'a52':'temporary corrective pulse and axis groups on stroke reversals',
  'a53':'nested A47 thresholds at all active A49 and A50 episodes',
  'a54':'A47 v01 new development stress set full paired runs',
  'a55':'A47 v01 new development standard set full paired runs',
  'a56':'two-scale angular agreement with crest and reversal',
  'a58':'sensors at A54 newly observed activation boundaries',
  'a59':'moderate early cue after forward motion on nested episodes',
  'a60':'new balanced pressure screen with moderate reversal',
  'a61':'new balanced pressure screen with two-scale confirmation',
  'x08':'q09 on balanced family-by-pressure development screen',
  'x09':'q09 replay of A49, A50, A54, A55 with stop cues only',
  'a62':'two-scale confirmation on reobserved q09 machines',
  'a63':'single early stop supervisor with crest and direct reversal',
  'a64':'new full paired standard, matched stress, stick and long development',
  'a65':'full paired development confirmation',
  'a66':'independent windows for direct reversal and crest cue',
  'a67':'A59 direct-only diagnostic on newly observed A64 crest failure',
  'a68':'A59 direct-only diagnostic on all A64 activations',
  'a69':'knee separation and tracking lag before low-speed reversal',
  'x10':'new family-balanced low-speed stop development bank',
  'a70':'A69 first-cue recovery on X10 with full trigger audit',
  'a71':'single hip-knee-pitch admission after A69 p00 first crossing',
  'a72':'A71 guard ablation on the X10 trigger panel',
  'x11':'additional low-speed family-balanced development panel',
  'a73':'first-cue admission and trigger audit on X11',
  'a74':'direct A59 replay on X10 new slide after ten stop samples',
  'a75':'A59 with first-cue veto in initial eleven stop samples',
  'a76b':'early warning veto on both first cues after A71',
  'a77':'A75 direct timing veto on X11 warnings',
  'a78':'new full paired development confirmation after timing correction',
  'a79':'new low-speed confirmation with matched pressure and full paired scoring',
  'a80':'A75 veto after knee separation has already begun to shrink',
  'x01':'q09 fresh development controls',
}

def csv_header():
    return "batch purpose began_utc seconds workers launch_head candidate_source_sha256 variants machines cases simulations replay stats_sha256 design_sha256 evidence".split()

@functools.lru_cache(maxsize=3)
def baseline(name):
    if name=='train':return {key(r):r for r in rows()}
    return data(name)["code"]

def source_group(name,design):
    if "code" in design["variants"]:return name
    for a in reversed(design['command'][1:]):
        if a.startswith("x") and (OUT/a/"complete.json").exists():return a
    return "train"

def row_summary(name):
    folder=OUT/name
    summary=ARCH/(name+'.json')
    if summary.exists():return json.loads(summary.read_text())['audit']
    confirm=json.loads((folder/"complete.json").read_text())
    assert seal(folder)==confirm["hash"]
    design=json.loads((folder/'design.json').read_text())
    ref=source_group(name,design)
    params=design["variants"]
    cases=design["cases"];keys={tuple(c) for c in cases}
    assert all(9610000<=s<9610096 or 9620000<=s<9630000 for s,*_ in cases)
    total=sum(confirm["n"].values())
    assert total==len(cases)*len(params)
    module=Path(design['command'][0]).stem
    cmd="python -m v2.a."+module+" "+" ".join(design["command"][1:])
    row=[name,PURPOSE.get(name,name),
         datetime.fromtimestamp(design["start"],timezone.utc).isoformat(timespec="seconds"),round(confirm["elapsed"],3),
         design["workers"],design["version"],design["source"],len(params),
         len(set(c[0] for c in cases)),len(cases),total,cmd,confirm["hash"]["stats.jsonl"],confirm["hash"]["design.json"],
         "evidence/"+name+".json"]
    basis=baseline(ref)
    records=data(name)
    stat={};new={}
    for variant,d in records.items():
        assert keys==set(d)
        by_surface={}
        for k,r in d.items():
            c=by_surface.setdefault(r['kind'],Counter())
            c.update(dict(n=1,passed=int(r['success']),fell=int(r['fall'])))
            if variant!='code':
                c.update({x:y for x,y in compare(basis,{k:r}).items() if x not in ('fall','n')})
        stat[variant]=by_surface
        if variant!='code':
            new[variant]=[list(k)+[sorted(set(r['hard'])-set(basis[k]['hard']))] for k,r in d.items()
                if set(r['hard'])-set(basis[k]['hard'])]
    info=dict(audit=row,baseline=ref,variants=params,files=design["files"],results=stat,
              added_hard=new,local_snapshots="runs/v2/a/"+name)
    with summary.open('x') as file:json.dump(info,file,separators=(',',':'))
    return row

def main():
    ARCH.mkdir(exist_ok=True)
    names=[p.parent.name for p in sorted(OUT.glob("*/complete.json"))]
    history=sorted((row_summary(n) for n in names), key=lambda r:r[2])
    # Fill an omitted purpose in the presentation index only. Preserve
    # the first archived evidence byte-for-byte.
    for item in history:
        if item[0]==item[1]:item[1]=PURPOSE.get(item[0],item[1])
    with (ROOT/'index.csv').open('w',encoding='utf8',newline='') as f:
        writer=csv.writer(f,lineterminator='\n')
        writer.writerow(csv_header());writer.writerows(history)
    print(len(history),'batches',sum(v[10] for v in history),'episodes')

if __name__=="__main__":main()

