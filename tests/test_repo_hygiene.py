"""Repository markdown link integrity and domain-driven layout hygiene checks."""

from __future__ import annotations

from policies.verify import REPO_ROOT
from tests.repo_hygiene import audit_markdown_links, audit_repository


def test_active_markdown_links_zero_broken() -> None:
    assert audit_markdown_links(REPO_ROOT) == []


def test_repository_clean_domain_layout_hygiene() -> None:
    report = audit_repository(REPO_ROOT)
    assert report.active_sys_path_hacks == ()
    assert report.active_hardcoded_paths == ()
    assert report.broken_active_links == ()
    assert report.duplicate_groups_ge_1mb == ()
    assert set(report.top_level_dirs) == {
        ".github",
        "benchmarks",
        "docs",
        "policies",
        "real",
        "sim",
        "tests",
        "third_party",
    }
    for retired in (
        "src",
        "include",
        "csrc",
        "microduck",
        "research",
        "fusion_manual",
        "experiment01",
    ):
        assert retired not in report.top_level_dirs
