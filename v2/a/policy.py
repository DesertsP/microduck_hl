from pathlib import Path
from terrain.bench import PKG, HERE
DIR=Path(__file__).parent
def source():
    return "\n".join(p.read_text(encoding="utf8") for p in (
        PKG/"controller.c", HERE/"feedback.h", DIR/"impulse.c"))

