"""Tests for C compilation, ``policies/supervisor`` header includes, defines, and ``CPolicy``."""

from __future__ import annotations

import ctypes as ct

import numpy as np
import pytest

from policies.verify import FUSION_V1_DIR, verify_fusion_freeze
from sim.compiler import CPolicy, compile_source, load_library


def test_compile_with_supervisor_headers_and_defines() -> None:
    code = """
    #include "supervisor/abi.h"
    #include "supervisor/rise_damping.h"

    API int abi_obs_dim(void) {
    #ifdef TEST_ADD_ONE
        return MD_OBS_DIM + 1;
    #else
        return MD_OBS_DIM;
    #endif
    }

    API double damp_lead(void) {
        return MD_DAMP_PREDICT_LEAD_S;
    }
    """
    lib_plain = load_library(compile_source("test_sup_hdr_plain", code))
    lib_plain.abi_obs_dim.restype = ct.c_int
    lib_plain.damp_lead.restype = ct.c_double
    assert lib_plain.abi_obs_dim() == 61
    assert lib_plain.damp_lead() == 0.095

    lib_flagged = load_library(
        compile_source("test_sup_hdr_flagged", code, defines={"TEST_ADD_ONE": 1})
    )
    lib_flagged.abi_obs_dim.restype = ct.c_int
    assert lib_flagged.abi_obs_dim() == 62


def test_cpolicy_step_reset_and_validation_on_fusion_walk() -> None:
    walk, _, _ = verify_fusion_freeze()
    params = np.fromfile(FUSION_V1_DIR / "constants.bin", dtype="<f8")
    ctrl = CPolicy(compile_source("fusion_walk_cpolicy", walk), params)
    obs = np.zeros(61, dtype=np.float64)
    obs[5] = -1.0

    ctrl.reset()
    rc1, u1 = ctrl.step(obs)
    assert rc1 == 0
    assert u1.shape == (14,)
    assert np.isfinite(u1).all()

    ctrl.reset()
    rc2, u2 = ctrl.step(obs)
    assert rc2 == rc1
    np.testing.assert_array_equal(u1, u2)

    with pytest.raises(ValueError):
        ctrl.step(np.zeros(10, dtype=np.float64))
