"""When there is no support confidence or body-rate headroom, defer to q09.
Require a growth in excursion across the short and medium horizons rather
than a large instantaneous tilt. Check a range of margins on both cohorts.
"""
from . import elastic,quick,legacy,trial
import sys
def source():
    src=elastic.source()
    j=src.index('static int update')
    i=src.index('API int adaptive')
    h=src[j:i].replace('k[3]','20.')
    marker='    int timely=radius2<'
    h=h.replace(marker,"""    /* Reject disturbances not consistent with a forward stepping phase.
       Magnitude gates are shared by the two sides. Out-of-distribution
       sensor response is not a reason for stronger control. */
    double rate2=o[0]*o[0]+o[1]*o[1]+.20*o[2]*o[2];
    int permitted=fabs(o[49])<.025 && fabs(o[50])<.1 &&
                  rate2<=k[9]*k[9] && a[39]<=k[3] && fabs(o[1])<1.1;
    int timely=permitted && radius2<""")
    h=h.replace(' && fabs(o[1])<k[9]','')
    h=h.replace('&& (a[31]-.35*a[29])>=k[11]','&& (a[31]-a[30])>=k[11]')
    assert 'int timely=permitted' in h
    return src[:j]+h+src[i:]

def grid():
    out={}
    for i,(t,radius,slope,drift,cap,omega) in enumerate([
        (.105,.115,.0, .0,1.14,1.50),(.105,.115,.0,-.01,1.12,1.40),
        (.105,.11,.006,-.012,1.13,1.58),(.105,.118,.005,-.005,1.10,1.36),
        (.102,.113,.005,-.01,1.15,1.54),(.110,.117,.0,-.002,1.16,1.42),
        (.100,.110,.009,-.010,1.16,1.46),(.110,.117,.006,-.01,1.10,1.68),
        (.105,.115,.008,-.01,1.12,1.22),(.102,.108,.009,.005,1.08,1.33),
        (.108,.10,.01,-.01,1.13,1.46),(.108,.117,.014,.001,1.2,1.6),
        (.111,.117,-.002,-.005,1.09,1.65),(.106,.115,.015,-.008,1.19,1.46),
        (.102,.120,.0,-.01,1.22,1.16),(.099,.104,.012,-.012,1.14,1.38)
    ]):
        for j,(e,w) in enumerate([(-.78,.25),(-.85,.23)]):
            out[f'c{i:02d}{j}']=[t,e,-.68,cap,.75,radius,155,18,w,omega,slope,drift]
    return out
if __name__=='__main__':
    _,tag,cohort,n,*actors=sys.argv
    a=grid()
    if actors:a={name:a[name] for name in actors}
    if cohort=='initial':
        legacy.run(tag,source(),a,int(n))
    else:
        banks=['bank_novel'] if cohort=='other' else ['bank_pressure','bank_endurance']
        quick.run(tag,source(),a,banks,int(n))
