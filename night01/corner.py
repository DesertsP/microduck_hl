"""Repeat the transient study with expression-safe clamp operations."""
import sys
from . import reversal, portable, regress
from pathlib import Path


def init(packages):
    path, labels = packages.split(":")
    root = Path(path)
    assert "#define bound(" in (root/"controller.c").read_text()
    reversal.init(packages)


if __name__=="__main__":
    regress.init=init
    regress.suite=reversal.suite
    regress.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
