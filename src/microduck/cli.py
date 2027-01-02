"""Unified command-line interface for Microduck-HL."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys

from .controllers.registry import list_policies
from .eval.hygiene import audit_markdown_links, audit_repository
from .integrity import (
    verify_fusion_freeze,
    verify_g37_gains,
    verify_local_assets,
    verify_night01_policy,
    verify_sim_assets,
)
from .paths import BENCHMARKS_ROOT, DOCS_ROOT, REPO_ROOT
from .telemetry import compare_field_recordings


def _cmd_verify(check_local: bool) -> int:
    meta = verify_night01_policy()
    verify_sim_assets()
    _, _, fusion_lock = verify_fusion_freeze()
    gains = verify_g37_gains()
    print(f"[ok] policies/night01_main: id={meta['id']}, doubles={meta['doubles']}")
    print("[ok] sim assets & pinned csrc/engine: SHA-256 verified")
    print(f"[ok] policies/fusion_v1: sources={len(fusion_lock['sources'])} verified")
    print(f"[ok] policies/fusion_v1/gains.json: {len(gains)} locked G37 gains verified")
    if check_local:
        lock_sha = verify_local_assets()
        print(f"[ok] local private assets verified against assets.lock.json ({lock_sha[:12]})")
    return 0


def _cmd_audit_links() -> int:
    issues = audit_markdown_links(REPO_ROOT)
    if issues:
        for issue in issues:
            print(f"[broken] {issue.source} -> {issue.target}")
        return 1
    print("[ok] All active markdown relative links resolved cleanly.")
    return 0


def _cmd_audit_repo(as_json: bool) -> int:
    report = audit_repository(REPO_ROOT)
    if as_json:
        print(json.dumps(report.to_dict(), indent=2))
        return 0
    data = report.to_dict()
    print(f"Tracked files : {data['tracked_files']} ({data['total_mb']} MB)")
    print(f"Top-level dirs: {', '.join(data['top_level_dirs'])}")
    print(f"Active sys.path hacks   : {len(data['active_sys_path_hacks'])}")
    print(f"Active hardcoded paths  : {len(data['active_hardcoded_paths'])}")
    print(f"Broken active doc links : {len(data['broken_active_links'])}")
    print(
        f"Duplicates (>=1 MB)     : {data['duplicate_groups_ge_1mb_count']} groups "
        f"({data['duplicate_waste_mb']} MB wasted)"
    )
    print(f"Large files (>=10 MB)   : {data['large_files_ge_10mb_count']}")
    return 0


def _cmd_policies() -> int:
    for entry in list_policies():
        rel = entry.path.relative_to(REPO_ROOT).as_posix()
        print(f"{entry.id:20s} [{entry.status:19s}] {rel} -- {entry.description}")
    return 0


def _cmd_telemetry(check: bool) -> int:
    got = compare_field_recordings()
    if check:
        expected = json.loads((BENCHMARKS_ROOT / "field_comparison.json").read_bytes())
        if got != expected:
            print("[fail] Field telemetry mismatch against benchmarks/field_comparison.json")
            return 1
        print("[ok] Field m02/m03 telemetry matches benchmarks/field_comparison.json exactly.")
        return 0
    print(json.dumps(got, indent=2))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="microduck",
        description="Unified engineering CLI for Microduck-HL.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_verify = sub.add_parser("verify", help="Verify frozen policies, C engine, and sim assets.")
    p_verify.add_argument(
        "--local",
        action="store_true",
        help="Also verify private staged assets in MICRODUCK_LOCAL_DIR/local.",
    )

    sub.add_parser("policies", help="List frozen and active C controller bundles.")
    sub.add_parser("audit-readme", help="Print and validate README benchmark comparison summary.")
    sub.add_parser("audit-links", help="Check active markdown files for broken relative links.")

    p_repo = sub.add_parser("audit-repo", help="Audit repository footprint, duplicates, and hygiene.")
    p_repo.add_argument("--json", action="store_true", help="Emit machine-readable JSON.")

    p_tel = sub.add_parser("telemetry", help="Summarize local m02/m03 hardware sysid recordings.")
    p_tel.add_argument(
        "--check",
        action="store_true",
        help="Compare live recomputation against benchmarks/field_comparison.json.",
    )

    p_sim = sub.add_parser("sim", help="Run the MuJoCo simulator (forwards remaining flags to sim).")
    p_sim.add_argument("sim_args", nargs=argparse.REMAINDER)

    args = parser.parse_args(argv)
    if args.command == "verify":
        return _cmd_verify(args.local)
    if args.command == "policies":
        return _cmd_policies()
    if args.command == "audit-readme":
        return subprocess.call([sys.executable, str(DOCS_ROOT / "check_readme.py")], cwd=REPO_ROOT)
    if args.command == "audit-links":
        return _cmd_audit_links()
    if args.command == "audit-repo":
        return _cmd_audit_repo(args.json)
    if args.command == "telemetry":
        return _cmd_telemetry(args.check)
    if args.command == "sim":
        return subprocess.call([sys.executable, "-m", "sim", *args.sim_args], cwd=REPO_ROOT)
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
