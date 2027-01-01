"""One locked candidate, identical families across the two walk parents."""
from .bench import *
if __name__=="__main__":
    d=json.loads((HERE/"freeze.json").read_bytes())
    code=(HERE/"window.c").read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d["sha"]
    for parent,label in (("original","hold"),("unified","board")):
        cfg={"stock":[0]*6,"candidate":d["params"]}
        launch(label,design(d["start"],d["n"]),cfg,code,12,parent)
