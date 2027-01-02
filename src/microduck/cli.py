"""Unified CLI entry point for Microduck-HL (populated in Phase 3)."""

from __future__ import annotations

import sys


def main(argv: list[str] | None = None) -> int:
    print("microduck CLI ready (v0.2.0)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
