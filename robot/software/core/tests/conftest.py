"""Shared versioned inputs for the core tests."""

import json
from pathlib import Path

import pytest

from duk_core.contact.laws import CompliantContact
from duk_core.contact.rigid import RigidContact
from duk_core.contact.terrain import FlatTerrain
from duk_core.dynamics.inverse import static_equilibrium
from duk_core.dynamics.plant import DukPlant
from duk_core.experiments.runner import run_experiment
from duk_core.experiments.schema import load_spec
from duk_core.metrics.registry import benchmark_registry
from duk_core.robot.duk import build_duk_tree
from duk_core.robot.geometry import load_leg_geometry_json
from duk_core.robot.parameters import load_synthetic

_REPO = Path(__file__).resolve().parents[4]
_SYNTHETIC = _REPO / "research/experiments/duk-v3/synthetic.json"


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: exact benchmark specs, longer runtime")


@pytest.fixture(scope="session")
def geometry():
    return load_leg_geometry_json(_REPO / "robot/config/physical/duk_leg_geometry.json")


@pytest.fixture(scope="session")
def parameters():
    return load_synthetic(_SYNTHETIC)


@pytest.fixture
def duk(geometry, parameters):
    return build_duk_tree(geometry, parameters)


@pytest.fixture(scope="session")
def synthetic_contact():
    data = json.loads(_SYNTHETIC.read_text(encoding="utf-8"))
    assert data["status"] == "synthetic_research_only"
    return data["planar_contact"], CompliantContact(**data["whole_body"]["contact_law"])


@pytest.fixture
def rolling_plant(duk, synthetic_contact):
    mu = synthetic_contact[0]["high_friction"]
    return DukPlant(
        duk,
        contact=RigidContact(("rolling", "rolling")),
        terrain=FlatTerrain(),
        friction=(mu, mu),
    )


@pytest.fixture
def stance(rolling_plant):
    # Equal hip angles are a test configuration, not a hardware setpoint.
    return static_equilibrium(rolling_plant, 1.7)


@pytest.fixture(scope="session")
def slip_benchmark():
    spec = load_spec(_REPO / "research/benchmarks/estimation/slip_and_dropout.json")
    return spec, tuple(run_experiment(spec, registry=benchmark_registry()))
