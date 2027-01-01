"""Separate non-fall from completed teacher action. No new scoring or selection."""
from pathlib import Path
from collections import Counter
import gzip,json,sys,hashlib
HERE=Path(__file__).resolve().parent

def inspect(tag):
    path=HERE/'balance'/tag/'stats.gz'
    counts={n:Counter() for n in ('onnx','teacher_joint')}
    keys=[]
    with gzip.open(path) as f:
        for line in f:
            k,g=json.loads(line)
            if tag=='final01push':
                if k[-1]<=0:continue
            elif k[3]!='base' or k[5]=='grid':continue
            v=g['student']
            if not v['fall']:continue
            states={}
            for n,t in counts.items():
                a=g[n]
                state='fall' if a['fall'] else 'done' if a['done'] else 'refused' if a['refused'] else 'incomplete'
                states[n]=state
                t[state]+=1
                if state=='done':
                    t['done_student_post']+=v['tick']>=200
                    t['done_student_positive_pitch']+=v['pitch']>0
                    t['done_'+k[4]]+=1
                    t['done_limit']+='limit' in a['hard']
            if 'done' in states.values() or (tag=='final01original' and set(states.values())!={'fall'}):
                keys.append(dict(key=k,teacher=states,student_tick=v['tick'],student_pitch=v['pitch']))
    return dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(),counts=counts,examples=keys)

if __name__=='__main__':
    obj={t:inspect(t) for t in ('final01original','final01push')}
    out=HERE/'teacher_cases.json'
    if sys.argv[1:]==['--save']:
        with out.open('x',encoding='utf8',newline='\n') as f:
            json.dump(obj,f,indent=1)
            f.write('\n')
    if json.loads(out.read_bytes())!=obj:raise ValueError('teacher case mismatch')
    for t,a in obj.items():print(t,a['counts'])
