"""V2 route B. Concatenate the immutable q09 source with the balance extension."""
from pathlib import Path
from sim.native import PKG,verify
HERE=Path(__file__).parent

def source():
    verify()
    return '\n'.join(f.read_text(encoding='utf8') for f in (
        PKG/'controller.c',HERE/'support.h',HERE/'gain.h',HERE/'balance.c'))
