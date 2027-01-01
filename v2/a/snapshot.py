"""Package an assigned C candidate by exact compiled-source digest, without mutable training state."""
from .policy import DIR
from .runner import OUT,sha,seal,json,sys

def snapshot(name,params):
    assert name=="a76b" and params=="guarded"
    path=OUT/name
    assert seal(path)==json.loads((path/'complete.json').read_text())['hash']
    spec=json.loads((path/'design.json').read_text())
    coeff={"source_sha":spec["source"],"coefficients":spec["extra"]["beta"],
           "table_sha":spec["extra"]["data_sha"]}
    table=(DIR/"balance1.bin").read_bytes()
    assert sha(table)==coeff["table_sha"]
    from .latecue import guarded
    program=guarded(coeff["coefficients"],table)
    assert sha(program.encode())==spec["source"]
    knobs={name+n:k for n,k in spec["variants"].items() if k is not None}
    for label,data in ((name+"_coeff",coeff),(params,knobs)):
        target=DIR/(label+".json")
        text=json.dumps(data,indent=1)+"\n"
        if target.exists():assert target.read_text()==text
        else:
            with target.open("x",encoding="utf8") as f:f.write(text)
    print(name,spec["source"])
if __name__=="__main__":snapshot(*sys.argv[1:])

