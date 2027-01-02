"""Review complete DEVELOPMENT screenings, independent of their simulator."""
import sys, json,gzip
from .policy import HERE

def scores(*labels):
    for label in labels:
        path=HERE/'evidence'/label/'counts.json.gz'
        counts=json.loads(gzip.decompress(path.read_bytes()))['counts']
        for tag,stats in counts.items():
            all0=stats['all']; mat=stats.get('mat',{})
            delta=lambda c:c['gain']-c['loss']
            fail={k:delta(v) for k,v in stats.items() if k!='all' and delta(v)<0}
            yield (all0['wdiff']+all0['bad'],len(fail),-mat.get('saved',0),-all0['saved'],-delta(all0),label,tag,
                   all0['active'],all0['wdiff'],all0['bad'],all0['new'],all0['slide'],all0['saved'],all0['gain'],all0['loss'],all0['full'],
                   mat.get('saved',0),mat.get('full',0),mat.get('new',0),str(fail))
def review(*labels,n=10):
    print('batch variant active wood_diff bad new slide saved gain loss full mat_save mat_full mat_new lower')
    for row in sorted(scores(*labels))[:n]:print(*row[5:])
if __name__=='__main__':review(*sys.argv[1:])
