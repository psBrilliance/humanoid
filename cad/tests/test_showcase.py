"""The text -> part showcase (cad/SHOWCASE.md): every example still builds and passes every check a real part gets."""

import pytest

from humanoid_cad import rs01, showcase


@pytest.fixture(scope="module")
def motor():
  m = rs01.load()
  return m, rs01.features(m)


@pytest.mark.parametrize("name", sorted(showcase.EXAMPLES))
def test_example_builds_clean(name, motor, tmp_path):
  m, feat = motor
  assert showcase.build(name, m, feat, None, out=tmp_path, pictures=False)
  assert (tmp_path / f"{showcase.EXAMPLES[name][0]().name}.stl").stat().st_size > 0


def test_every_example_has_a_description():
  for name, (make, description) in showcase.EXAMPLES.items():
    assert len(description.split()) >= 20, name
