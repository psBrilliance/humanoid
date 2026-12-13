import pytest

from humanoid_cad import rs01


@pytest.fixture(scope="session")
def motor():
  return rs01.load()  # ~18 s: imports and normalises the official STEP once


@pytest.fixture(scope="session")
def feat(motor):
  return rs01.features(motor)
