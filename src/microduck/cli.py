"""Unified command-line interface for Microduck-HL."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys

from .compat import install_pth
from .controllers.registry import list_policies
from .eval.hygiene import audit_markdown_links, audit_repository
from .integrity import (
    audit_night01_freeze,
    verify_fusion_freeze,
    verify_g37_gains,
    verify_night01_core_freeze,
    verify_night01_policy,
    verify_sim_assets,
)
from .paths import DOCS_ROOT, REPO_ROOT


def _cmd_verify(full: bool) -> int:
    meta = verify_night01_policy()
    verify_sim_assets()
    _, _, fusion_lock = verify_fusion_freeze()
    gains = verify_g37_gains()
    core_count = verify_night01_core_freeze()
    print(f"[ok] policies/night01_main: id={meta['id']}, doubles={meta['doubles']}")
    print(f"[ok] night01 core freeze: {core_count} core inputs (lab, uv.lock, engine, policy) verified")
    print(f"[ok] fusion/frozen: sources={len(fusion_lock['sources'])} verified")
    print(f"[ok] v2/g37 gains: {len(gains)} locked values verified")
    if full:
        audit = audit_night01_freeze()
        print(
            f"[info] experiment01/FROZEN.json full inventory: "
            f"{audit['matched']}/{audit['total']} exact matches "
            f"({len(audit['mismatched'])} post-migration report scripts differ from night01)"
        )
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


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="microduck",
        description="Unified engineering CLI for Microduck-HL.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_verify = sub.add_parser("verify", help="Verify frozen policies, physics, and manifests.")
    p_verify.add_argument(
        "--full",
        action="store_true",
        help="Also verify every file recorded in experiment01/FROZEN.json.",
    )

    sub.add_parser("policies", help="List frozen and active C controller bundles.")
    sub.add_parser("audit-readme", help="Recount README benchmark tables from archived evidence.")
    sub.add_parser("audit-links", help="Check active markdown files for broken relative links.")

    p_repo = sub.add_parser("audit-repo", help="Audit repository footprint, duplicates, and hygiene.")
    p_repo.add_argument("--json", action="store_true", help="Emit machine-readable JSON.")

    sub.add_parser("install-compat", help="Install microduck_research.pth for legacy imports.")

    p_sim = sub.add_parser("sim", help="Run the MuJoCo simulator (forwards remaining flags to sim).")
    p_sim.add_argument("sim_args", nargs=argparse.REMAINDER)

    args = parser.parse_args(argv)
    if args.command == "verify":
        return _cmd_verify(args.full)
    if args.command == "policies":
        return _cmd_policies()
    if args.command == "audit-readme":
        return subprocess.call([sys.executable, str(DOCS_ROOT / "check_readme.py")], cwd=REPO_ROOT)
    if args.command == "audit-links":
        return _cmd_audit_links()
    if args.command == "audit-repo":
        return _cmd_audit_repo(args.json)
    if args.command == "install-compat":
        pth = install_pth()
        print(f"[ok] Installed {pth}")
        return 0
    if args.command == "sim":
        return subprocess.call([sys.executable, "-m", "sim", *args.sim_args], cwd=REPO_ROOT)
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
