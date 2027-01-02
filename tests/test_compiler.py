"""Tests for the unified C compiler wrapper and include/microduck headers."""

from __future__ import annotations

import ctypes as ct
from pathlib import Path

from microduck.compiler import compile_source, load_library


def test_compile_with_microduck_headers_and_defines(tmp_path: Path) -> None:
    code = r"""
#include "microduck/abi.h"
#include "microduck/fusion_state.h"

#ifndef TEST_BIAS
#define TEST_BIAS 0
#endif

API int abi_probe(void) {
    return MD_OBS_DIM * 100 + MD_ACT_DIM + TEST_BIAS;
}

API int state_probe(void) {
    return MD_S_TASK_MODE + MD_S_RISE_FLOW_DONE + MD_SEAT_DONE;
}
"""
    lib_a_path = compile_source("header_probe", code, cache_dir=tmp_path)
    lib_a_again = compile_source("header_probe", code, cache_dir=tmp_path)
    assert lib_a_path == lib_a_again

    lib_b_path = compile_source(
        "header_probe",
        code,
        defines={"TEST_BIAS": 7},
        cache_dir=tmp_path,
    )
    assert lib_b_path != lib_a_path

    lib_a = load_library(lib_a_path)
    lib_b = load_library(lib_b_path)
    lib_a.abi_probe.restype = ct.c_int
    lib_a.state_probe.restype = ct.c_int
    lib_b.abi_probe.restype = ct.c_int

    assert lib_a.abi_probe() == 6114
    assert lib_b.abi_probe() == 6121
    assert lib_a.state_probe() == 3600 + 3753 + 902
