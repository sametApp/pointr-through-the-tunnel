"""Pytest fixtures and data/parity skip helpers."""

from __future__ import annotations

from pathlib import Path

import pytest

from tunnel_pos.io_sync import load_config, load_tags

REPO_ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return REPO_ROOT


@pytest.fixture(scope="session")
def default_cfg() -> dict:
    return load_config(REPO_ROOT / "configs" / "default_config.json")


@pytest.fixture(scope="session")
def scenario_tags() -> dict[str, list[str]]:
    return load_tags(REPO_ROOT / "configs" / "scenario_tags.json")


def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    has_data = (REPO_ROOT / "data" / "gsdc_s20ultra_8drives_data" / "train").exists()
    has_kaggle = (REPO_ROOT / "kaggle" / "EKF_WithGyro" / "out_2d_ekf_v2_results" / "data").exists()

    skip_data = pytest.mark.skip(reason="data/gsdc_s20ultra_8drives_data/train not available")
    skip_parity = pytest.mark.skip(reason="kaggle/ reference CSVs or data/ not available")

    for item in items:
        if "parity" in item.keywords and (not has_data or not has_kaggle):
            item.add_marker(skip_parity)
        elif "data" in item.keywords and not has_data:
            item.add_marker(skip_data)
