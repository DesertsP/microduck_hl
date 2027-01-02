"""Shared evaluation scoring, revision grading, statistical inference, and repo hygiene."""

from .hygiene import LinkIssue, RepoAuditReport, audit_markdown_links, audit_repository
from .inference import cdf, interval, paired_bootstrap, pairs, summary, upper
from .metrics import (
    count_gait_alternations,
    extract_tilt_yaw,
    p95_mm,
    summarize_paired_deltas,
)
from .revision import dual, grade
from .scoring import angles, assess, dist, sliding, support, switches

__all__ = [
    "LinkIssue",
    "RepoAuditReport",
    "angles",
    "assess",
    "audit_markdown_links",
    "audit_repository",
    "cdf",
    "count_gait_alternations",
    "dist",
    "dual",
    "extract_tilt_yaw",
    "grade",
    "interval",
    "p95_mm",
    "paired_bootstrap",
    "pairs",
    "sliding",
    "summarize_paired_deltas",
    "summary",
    "support",
    "switches",
    "upper",
]
