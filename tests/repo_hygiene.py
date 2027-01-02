"""Repository architectural hygiene, markdown link checking, and footprint audit (100% stdlib).

Run directly with ``python tests/repo_hygiene.py`` (pass ``--json`` for machine output).
"""

from __future__ import annotations

import argparse
import collections
import hashlib
import json
import re
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

REPO_ROOT: Path = Path(__file__).resolve().parent.parent

LINK_RE = re.compile(r"(!?\[[^\]]*\]\()([^)\s]+)(\))")
FROZEN_MARKDOWN = frozenset({"CHALLENGE.md", "docs/acceptance.md"})
SYS_PATH_MUTATION_RE = re.compile(r"\bsys\.path\.(?:insert|append)\s*\(")
HARDCODED_PATH_RE = re.compile(r"microduck_heuristic|microduck_deploy|C:\\\\|C:/Users")
EXEMPT_PATH_RESOLVERS = frozenset(
    {
        "sim/paths.py",
        "real/fusion/field_compare.py",
        "tests/repo_hygiene.py",
    }
)


@dataclass(frozen=True)
class LinkIssue:
    source: str
    target: str


@dataclass(frozen=True)
class DuplicateGroup:
    size_bytes: int
    sha256: str
    paths: tuple[str, ...]

    @property
    def wasted_bytes(self) -> int:
        return self.size_bytes * (len(self.paths) - 1)


@dataclass(frozen=True)
class RepoAuditReport:
    tracked_files: int
    total_bytes: int
    top_level_dirs: tuple[str, ...]
    active_sys_path_hacks: tuple[str, ...]
    active_hardcoded_paths: tuple[str, ...]
    broken_active_links: tuple[LinkIssue, ...]
    duplicate_groups_ge_1mb: tuple[DuplicateGroup, ...]
    duplicate_waste_bytes: int
    large_files_ge_10mb: tuple[tuple[str, int], ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "tracked_files": self.tracked_files,
            "total_mb": round(self.total_bytes / 1e6, 2),
            "top_level_dirs": list(self.top_level_dirs),
            "active_sys_path_hacks": list(self.active_sys_path_hacks),
            "active_hardcoded_paths": list(self.active_hardcoded_paths),
            "broken_active_links": [asdict(i) for i in self.broken_active_links],
            "duplicate_groups_ge_1mb_count": len(self.duplicate_groups_ge_1mb),
            "duplicate_waste_mb": round(self.duplicate_waste_bytes / 1e6, 2),
            "large_files_ge_10mb_count": len(self.large_files_ge_10mb),
            "top_large_files": [
                {"path": p, "size_mb": round(s / 1e6, 2)}
                for p, s in self.large_files_ge_10mb[:15]
            ],
        }


def audit_markdown_links(repo_root: Path | None = None) -> list[LinkIssue]:
    """Verify every relative markdown link outside frozen historical specification files."""
    root = (repo_root or REPO_ROOT).resolve()
    issues: list[LinkIssue] = []
    for md in sorted(root.rglob("*.md")):
        rel = md.relative_to(root).as_posix()
        if rel.startswith((".venv/", "local/", "runs/")):
            continue
        if rel in FROZEN_MARKDOWN:
            continue
        text = md.read_text("utf-8", errors="replace")
        for match in LINK_RE.finditer(text):
            target = match.group(2)
            if target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            path_part = target.partition("#")[0]
            if not path_part:
                continue
            if not (md.parent / path_part).resolve().exists():
                issues.append(LinkIssue(source=rel, target=target))
    return issues


def audit_repository(repo_root: Path | None = None) -> RepoAuditReport:
    """Compute tracked footprint, duplicates, active-layer smells, and doc link status."""
    root = (repo_root or REPO_ROOT).resolve()
    tracked = subprocess.check_output(
        ["git", "-C", str(root), "ls-files"],
        text=True,
    ).splitlines()

    top_dirs = sorted({p.split("/")[0] for p in tracked if "/" in p})
    total_bytes = 0
    by_size: dict[int, list[str]] = collections.defaultdict(list)
    large_files: list[tuple[str, int]] = []
    active_sys_path: list[str] = []
    active_hardcoded: list[str] = []

    for rel in tracked:
        fp = root / rel
        if not fp.is_file():
            continue
        sz = fp.stat().st_size
        total_bytes += sz
        if sz >= 1024 * 1024:
            by_size[sz].append(rel)
        if sz >= 10 * 1024 * 1024:
            large_files.append((rel, sz))

        is_active_py = (
            rel.endswith(".py")
            and not rel.startswith(("third_party/", "real/q09/", "real/runtime69/"))
            and rel not in EXEMPT_PATH_RESOLVERS
        )
        if is_active_py:
            text = fp.read_text("utf-8", errors="replace")
            if SYS_PATH_MUTATION_RE.search(text):
                active_sys_path.append(rel)
            if HARDCODED_PATH_RE.search(text):
                active_hardcoded.append(rel)

    dup_buckets: dict[tuple[int, str], list[str]] = collections.defaultdict(list)
    for sz, rels in by_size.items():
        if len(rels) < 2:
            continue
        for rel in rels:
            digest = hashlib.sha256((root / rel).read_bytes()).hexdigest()
            dup_buckets[(sz, digest)].append(rel)

    duplicates = [
        DuplicateGroup(size_bytes=sz, sha256=digest, paths=tuple(sorted(rels)))
        for (sz, digest), rels in dup_buckets.items()
        if len(rels) > 1
    ]
    duplicates.sort(key=lambda g: -g.wasted_bytes)
    large_files.sort(key=lambda item: -item[1])

    return RepoAuditReport(
        tracked_files=len(tracked),
        total_bytes=total_bytes,
        top_level_dirs=tuple(top_dirs),
        active_sys_path_hacks=tuple(sorted(active_sys_path)),
        active_hardcoded_paths=tuple(sorted(active_hardcoded)),
        broken_active_links=tuple(audit_markdown_links(root)),
        duplicate_groups_ge_1mb=tuple(duplicates),
        duplicate_waste_bytes=sum(g.wasted_bytes for g in duplicates),
        large_files_ge_10mb=tuple(large_files),
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Audit repository links, footprint, and hygiene.")
    parser.add_argument("--json", action="store_true", help="Emit machine-readable JSON.")
    args = parser.parse_args(argv)
    report = audit_repository(REPO_ROOT)
    data = report.to_dict()
    if args.json:
        print(json.dumps(data, indent=2))
    else:
        print(f"Tracked files : {data['tracked_files']} ({data['total_mb']} MB)")
        print(f"Top-level dirs: {', '.join(data['top_level_dirs'])}")
        print(f"Active sys.path hacks   : {len(data['active_sys_path_hacks'])}")
        print(f"Active hardcoded paths  : {len(data['active_hardcoded_paths'])}")
        print(f"Broken active doc links : {len(data['broken_active_links'])}")
        for issue in report.broken_active_links:
            print(f"  [broken] {issue.source} -> {issue.target}")
        print(
            f"Duplicates (>=1 MB)     : {data['duplicate_groups_ge_1mb_count']} groups "
            f"({data['duplicate_waste_mb']} MB wasted)"
        )
        print(f"Large files (>=10 MB)   : {data['large_files_ge_10mb_count']}")
    return int(
        bool(
            report.broken_active_links
            or report.active_sys_path_hacks
            or report.active_hardcoded_paths
        )
    )


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
