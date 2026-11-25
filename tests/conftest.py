import os
import subprocess
from pathlib import Path

import pytest

from fixtureaction import FixtureClient

ROOT = Path(__file__).parent.parent
SIM = Path(os.environ.get("FIXTUREACTION_SIM", ROOT / "firmware/build-host/fixtureaction-sim"))


@pytest.fixture
def sim():
    """The firmware's core on a pseudo terminal; yields its process, with .port."""
    if not SIM.exists():
        pytest.fail(f"{SIM} is missing; build it: cd firmware && cmake --workflow --preset host")
    process = subprocess.Popen([SIM], stdout=subprocess.PIPE, text=True)
    process.port = process.stdout.readline().strip()
    yield process
    process.kill()
    process.wait()


@pytest.fixture
def fixture(sim):
    with FixtureClient(sim.port) as client:
        yield client
