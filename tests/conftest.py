"""Shared fixtures. Tests run with plain Python (no bpy); Blender checks run locally."""

import os
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
BLEND_ENV = "HBC_STAGE_03_3_BLEND"


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return REPO_ROOT


@pytest.fixture(scope="session")
def stage_scripts() -> list[Path]:
    return sorted(REPO_ROOT.glob("horizon_bc_stage*.py"))


@pytest.fixture(scope="session")
def stage_03_3_blend() -> Path:
    """Path of the accepted Stage 03.3 model, given locally via HBC_STAGE_03_3_BLEND."""
    value = os.environ.get(BLEND_ENV)
    if not value:
        pytest.skip(f"{BLEND_ENV} not set (Stage 03.3 .blend is kept outside Git)")
    return Path(value).expanduser()
