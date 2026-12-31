"""Keep foot geometry constant while varying activity thresholds and release time.
Score total loaded contact travel, never reward unloading to restart a slip interval."""
import sys
from . import still_geometry as geom


def roster(group):
    if group!="damping":
        return original(group)
    a=geom.parent("quiet03_75")
    out={"quiet03_75":a, "hold01_35":geom.parent("hold01_35")}
    for gate in (.018,.026,.034,.044):
        for decay in (.62,.84,.95):
            for gap in (.0006,.002,.004):
                p=a.copy()
                p[21]=gate
                p[23]=decay
                p[26]=gap
                out["d"+str(len(out))]=p
    for tau in (.002,.00055,.0001):
        for band in (.001,.003,.006):
            p=a.copy()
            p[24]=tau
            p[26]=band
            out["d"+str(len(out))]=p
    return out


original=geom.roster
geom.roster=roster

if __name__=="__main__":
    geom.run(*sys.argv[1:3], *map(int,sys.argv[3:]))
