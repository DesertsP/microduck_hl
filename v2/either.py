"""C37. Let the first justified motion correction own the current bout.

Onset, limits and recovery are those of the selected observer. A second
observer may keep updating from the same sensors but must not stack another
motion correction or interrupt the first. Only an extended settled stop may
clear the choice. A59 has its own braking interlock after this arbitration.
"""
from . import trial as t,assemble,pairing
from .b import b50
import sys,json

GATE="""
    /* Reserve 3498..3499 after the 296-value braking state. Re-arm when
       neither controller has pending writes and 30 calls have stayed quiet.
       Never force a change of owner during a continuous command. */
    int calm=fabs(o[48])<.02 && fabs(o[49])<.02 && fabs(o[50])<.06 &&
             o[3]*o[3]+o[4]*o[4]<.0049 &&
             o[0]*o[0]+o[1]*o[1]+o[2]*o[2]<.81;
    if(!calm || s[3822]>0. || s[3522]>0.)s[3498]=0.;
    else if(++s[3498]>=30.)s[3499]=0.;
    double pred=prediction(a,o,u);
    if(s[3499]==2.){
        a[0]=a[22]=a[23]=a[36]=0.;
        return APPLIED;
    }
    if(!update(a,o,pred))return APPLIED;
    s[3499]=1.;
"""

def build(name,family,actor,stop='m00',support='B50'):
    folder=t.ROOT/'v2/evidence'/family
    d=json.loads((folder/'design.json').read_bytes())
    src=(folder/'source.c').read_text('utf8')
    assert d['controller']==t.sha(src.encode()) and d['stage']=='development_replay'
    reserve=support in ('G50','H50')
    if support=='B76':
        from .b import b76 as observer
    else:
        assert support in ('B50','G50','H50')
        observer=b50
    s=assemble.with_b30(src,observer)
    if reserve:
        arm='    if(post_wake_b(o,a))a[22]=218.+fabs(k[7]);'
        assert s.count(arm)==1
        s=s.replace(arm,"""    /* Budget at the first request for moving authority. The B regulator
       clips its compensator at 0.80 rad/s. Preserve 30 percent of that
       range and avoid driving the heading loop into cross-track drift.
       These are onboard estimates only. Do not retry a rejected cue. */
    double was=a[109];
    int wake=post_wake_b(o,a);
    if(wake && was==0. && a[109]==1. && !s[590]){
        double command=k[3]*(.18-4.*s[160]-.18*s[161]);
        if(fabs(command)>.56 || fabs(s[168])>.075){
            a[109]=-1.;
            wake=0;
        }
    }
    if(wake)a[22]=218.+fabs(k[7]);""")
        if support=='H50':
            # Apply B50's original high-roll reserve to any direction of
            # the recent peak, including predominantly sagittal motion.
            old='if(wake && was==0. && a[109]==1. && !s[590])'
            assert s.count(old)==1
            s=s.replace(old,'if(wake && was==0. && a[109]==1.)')
            s=s.replace('if(fabs(command)>.56 || fabs(s[168])>.075)',
                'if(a[107]>.130*.130 || (!s[590] && (fabs(command)>.56 || fabs(s[168])>.075)))')
    one='    if(!update(a,o,prediction(a,o,u)))return APPLIED;'
    two='    if(primary_active){a[22]=0.;return APPLIED;}'
    assert s.count(one)==1 and s.count(two)==1
    s=s.replace(one,GATE)
    s=s.replace(two,"""    if(primary_active||s[3499]==1.){
        a[0]=a[22]=a[23]=a[24]=a[25]=0.;
        return APPLIED;
    }
    if(a[22]>0.)s[3499]=2.;""")
    if stop!='off':
        assert stop in ('m00','late')
        s=pairing.add_stop(s,stop)
    assemble.package(t.OUT/'proposals'/name,s,name,d['variants'][actor],
        dict(arbiter='first to claim',parent=family,motion=actor,first=d['controller'],
             second=observer.C_SHA256,support=support,reserve=reserve,after=stop,brake_sha=pairing.BRAKES.get(stop)))
if __name__=='__main__':build(*sys.argv[1:])
