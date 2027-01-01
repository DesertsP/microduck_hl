"""Read-only audit of every new P37 slide flag, including cases in the filter panels."""
import gzip
import json
from pathlib import Path

from v2.check import require

HERE=Path(__file__).resolve().parent


def rows(folder,actor,filtered):
    with gzip.open(folder/"stats.jsonl.gz","rb") as stream:
        for line in stream:
            r=json.loads(line)
            if r["actor"]!=actor:
                continue
            key=tuple(r[k] for k in ("seed","task","kind","stress"))
            if filtered:
                key+=(r["profile"],)
            yield key,r


def compare():
    total=0
    for suite,base,dev,count in (
        ("main","../evidence/F25","../evidence/F25",4480),
        ("second","../evidence/F15","confirm37",8960),
        ("stresses","../evidence/F24","../evidence/F24",1824),
        ("forward","../evidence/F23","../evidence/F23",432),
        ("filter","../interaction/evidence","followup/filters",7168)):
        filtered=suite=="filter"
        matched=dict(rows(HERE/dev,"P37",filtered))
        require(len(matched)==count,"candidate keys")
        for key,a in rows(HERE/base,"code",filtered):
            if filtered and key not in matched:
                continue
            b=matched.pop(key)
            if a["slip_mm"]<=50<b["slip_mm"]:
                require("slide" not in a["hard"] and "slide" in b["hard"],"flag")
                print(suite,*key,a["fall"],b["fall"],round(b["slip_mm"],2),b["errors"])
                total+=1
        require(not matched,"unpaired")
    require(total==6,"slide crossing count")


if __name__=="__main__":
    compare()
