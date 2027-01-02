"""Print timing and direction summaries from the reviewed archive."""
import statistics
from .review import read
def show(group):
    rows=read('follow_'+group)
    controls=rows[1::2]if group=='old'else [(k,g)for k,g in rows if not g['student']['fall']]
    main=rows[::2]if group=='old'else [(k,g)for k,g in rows if g['student']['fall']]
    print(group,len(main),len(controls))
    for name in ['student','teacher_joint','locked']:
        print(name,[(sum(g[name]['fall']for k,g in panel),sum(g[name]['done']for k,g in panel))for panel in (main,controls)])
        for a in ['+14','199']:
            v=[]
            for k,g in main:
                t=k[7]+14 if a=='+14' else 199
                if all(not g[n]['fall']or g[n]['tick']>t for n in ['student','teacher_joint','locked']):
                    v.append(g[name]['motion'][str(t)])
            if v:print(a,len(v),[round(statistics.median(x),2) for x in zip(*v)],round(statistics.mean(x[3]for x in v),3))
if __name__=='__main__':
    for t in ['old','new']:show(t)
