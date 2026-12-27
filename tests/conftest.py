"""Shared pytest fixtures for pib3 tests."""

import sys

import pytest

# Hardware scripts named like tests: they need a robot and take --host on the
# command line, so pytest must not collect them.
collect_ignore = ["test_low_latency.py"]


@pytest.fixture(autouse=True)
def clear_module_caches():
    """Clear all module-level caches before each test.

    Prevents stale cached data from leaking between tests and causing
    order-dependent failures.
    """
    # Clear joint limits cache
    from pib3.backends.base import clear_joint_limits_cache
    clear_joint_limits_cache()

    yield

    # Clear again after test to avoid polluting the next one
    clear_joint_limits_cache()

    # Clear DH model caches (only if dh_model was imported: that takes seconds)
    dh_model = sys.modules.get("pib3.dh_model")
    if dh_model is not None:
        dh_model.clear_caches()


@pytest.fixture(autouse=True)
def forget_robots():
    """No robot of an earlier test may still listen for Ctrl+C."""
    yield
    from pib3.safety import SigintGuard
    for token in list(SigintGuard._callbacks):
        SigintGuard.remove(token)
