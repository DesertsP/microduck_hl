"""One passive wood-floor session. No network unless --record is explicit."""
import argparse,collections,gzip,hashlib,importlib.util,json,math,sys,time
from pathlib import Path
from unittest.mock import patch
HERE=Path(__file__).resolve().parent
SYS=HERE.parents[1]/'microduck_deploy/sysid'
PINS={'capture':'408375a0d5b787d1a5889146dd237cd9f2e26aed304dc4d312d9fe8cf2d2aa0e',
      'probe':'b3ac629e79b49c3af7c6bc92a8fac5eee4420d9f5f20e660517f15a0b36d0db4',
      'analyze':'6566b1dd92b874adb8a8356fc83c98ac5798e308c348dca5cdca1709514d2cf1'}
BUILD='mdzero69-q12'
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def module(name):
    p=SYS/(name+'.py')
    if digest(p)!=PINS[name]:raise ValueError('Review changed local dependency '+name)
    spec=importlib.util.spec_from_file_location('local_'+name,p)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod
def vector(a,n):
    return isinstance(a,list) and len(a)==n and all(isinstance(v,(float,int)) and math.isfinite(v) for v in a)
class Session:
    def __init__(self,live=False):
        self.live=live
        self.first=self.prev=self.bus=self.build=self.volts=None
        self.ready=False
        self.flags=set()
        self.frames=0
        self.segments=[]
        self.markers=[]
        self.counts=collections.Counter()
        self.last_print=-1
    def show(self,*args):
        if self.live:print(*args,flush=True)
    def warn(self,reason):
        if reason not in self.flags:
            self.flags.add(reason)
            self.show('注意：不要开始新动作。采集器不会停机。',reason)
    def feed(self,obj):
        k=obj['kind'];d=obj.get('data',{})
        if k=='status':
            m=obj['method']
            if m=='robot.zeroStatus':
                if d.get('build')!=BUILD or d.get('ort_absent') is not True:
                    raise ValueError('q12 identity or ORT check failed. No version changes attempted.')
                self.build=obj['end_ns']
            elif m=='robot.health':
                v=(d.get('battery') or {}).get('volts')
                if isinstance(v,(int,float)) and math.isfinite(v) and v>0:self.volts=(obj['end_ns'],v)
            elif m=='robot.busStatus':
                if d.get('imu_ready') is True and d.get('all_joints_fresh') is True:self.bus=obj['end_ns']
                elif self.ready:self.warn('反馈缺失或 IMU 未就绪')
            return
        if k!='frame':return
        if obj['seq']!=self.frames:raise ValueError('sequence gap')
        self.frames+=1
        t=d['t_ns'];now=obj['received_ns']
        if self.first is None:self.first=t
        age=(t-self.first)/1e9
        if self.prev is not None and not 0<t-self.prev<=30000000:self.counts['timing_anomalies']+=1
        self.prev=t
        safe=d['safety']
        for label,v,n in [('joints',d.get('joints'),15),('velocities',d.get('velocities'),15),
            ('targets',d.get('targets'),15),('gyro',d['imu'].get('gyro'),3),
            ('gravity',safe.get('gravity'),3),('requested',d['move'].get('requested'),3),
            ('applied',d['move'].get('applied'),3)]:
            if not vector(v,n):self.warn('缺字段 '+label)
        if vector(d.get('currents_ma'),15):self.counts['current_frames']+=1
        fallen=safe.get('fallen') is True
        if fallen:self.warn('fallen')
        policy=d['policy']
        if policy=='read_hold':self.counts['read_hold']+=1
        if self.ready and now-self.volts[0]>4e9:self.warn('电压数据过期')
        if self.ready and (not self.bus or now-self.bus>2e9 or now-self.build>12e9):self.warn('状态订阅过期')
        if self.ready and policy=='read_hold' and self.segments and self.segments[-1]['policy'] in ('sit','rise'):
            self.warn('坐起期间缺读')
        if not self.segments or self.segments[-1]['policy']!=policy or self.segments[-1]['fallen']!=fallen:
            self.segments.append(dict(policy=policy,fallen=fallen,seq=obj['seq'],t_ns=t,elapsed=round(age,3)))
            self.show(f'{age:6.2f}s',policy,'fallen' if fallen else '')
        self.segments[-1].update(last=obj['seq'],end_ns=t)
        if not self.ready and self.build and self.bus and self.volts and 0<=now-self.build<10e9 and 0<=now-self.bus<1.5e9 and 0<=now-self.volts[0]<3e9 and age>=5 and self.frames>=220 and not self.flags:
            self.ready=True
            self.show('记录就绪：q12 只读，非动作许可。请按现场保护流程操作。')
        if self.live and int(age)>self.last_print:
            self.last_print=int(age)
            v=self.volts[1] if self.volts else None
            self.show(f'T+{int(age):03d}s',policy,'V',v,'暂停新动作' if self.flags else ('记录中' if self.ready else '等待数据核对'))
        if not self.ready and age>=12:self.warn('初始数据不完整，请保持静止')
        if self.live and sys.platform=='win32' and sys.stdin.isatty():
            import msvcrt
            if msvcrt.kbhit():
                key=msvcrt.getwch().lower()
                if key in ('v','h','x'):
                    self.markers.append(dict(key=key,seq=obj['seq'],nearest_received_t_ns=t,local_ns=time.time_ns()))
                    self.show('本地标记',key,round(age,2))
    def report(self):
        if not self.build:raise ValueError('missing q12 status')
        return dict(build=BUILD,frames=self.frames,ready=self.ready,warnings=sorted(self.flags),
                    counts=self.counts,segments=self.segments,markers=self.markers)
def inspect(path):
    if path.name!='samples.jsonl.gz' or digest(path)!=(path.parent/'SHA256SUMS').read_text().split()[0]:
        raise ValueError('missing or invalid recording digest')
    session=Session()
    with gzip.open(path) as src:
        for line in src:session.feed(json.loads(line))
    summary=module('analyze').analyze(path)
    return dict(**session.report(),analysis=summary)
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    group=ap.add_mutually_exclusive_group()
    group.add_argument('--record',action='store_true')
    group.add_argument('--review',type=Path)
    ap.add_argument('--seconds',type=int,default=180,choices=range(30,601),metavar='30..600')
    args=ap.parse_args()
    if args.review:
        info=inspect(args.review)
        print(info['frames'],info['counts'],info['warnings'])
        for v in info['segments']:
            if v['policy'] in ('rise','sit'):print(v)
        return
    cap=module('capture')
    module('analyze')
    if digest(SYS/'probe.py')!=PINS['probe']:raise ValueError('probe changed')
    cap.key_for_board()
    if not args.record:
        print('Local checks OK. No SSH connection.');return
    session=Session(live=True)
    def stream(lines):
        for line in lines:
            before=len(session.markers)
            session.feed(json.loads(line))
            if len(session.markers)>before:
                with (where[0]/'markers.jsonl').open('a',encoding='utf8') as marks:
                    print(json.dumps(session.markers[-1]),file=marks)
            yield line
    original=cap.archive
    where=[]
    def save(lines,out,label):
        where.append(out.parent)
        return original(stream(lines),out,label)
    with patch.object(cap,'archive',save),patch.object(sys,'argv',['capture.py','--label','wood','--seconds',str(args.seconds)]):
        cap.main()
    path=where[0]/'samples.jsonl.gz'
    report=inspect(path)
    report['markers']=session.markers
    report['source_sha256']=digest(path)
    with (where[0]/'session.json').open('x',encoding='utf8') as f:
        json.dump(report,f,ensure_ascii=False,allow_nan=False,indent=2)
    print('记录结束，不改变机器人状态。',report['frames'],report['warnings'],where[0])
if __name__=='__main__':main()
