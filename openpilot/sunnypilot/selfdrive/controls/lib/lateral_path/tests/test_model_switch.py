from types import SimpleNamespace as N

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.model_switch import SmallModelWeight, FADE_T

DT = 0.01
BIG, SMALL = N(big=True), N(big=False)


def test_no_model_yet_keeps_the_weight():
  w = SmallModelWeight(DT)
  assert w.update(None, True) == 0.0 and w.update(None, False) == 0.0


def test_follows_at_once_while_lateral_is_off():
  w = SmallModelWeight(DT)
  assert w.update(SMALL, False) == 1.0
  assert w.update(BIG, False) == 0.0


def test_fades_over_two_seconds_while_steering():
  w = SmallModelWeight(DT)
  w.update(BIG, False)
  up = [w.update(SMALL, True) for _ in range(int(FADE_T / DT) + 20)]
  assert abs(up[int(FADE_T / DT / 2) - 1] - 0.5) < 0.01 and up[-1] == 1.0
  assert max(b - a for a, b in zip(up, up[1:])) <= DT / FADE_T + 1e-9      # no step
  down = [w.update(BIG, True) for _ in range(int(FADE_T / DT) + 20)]
  assert abs(down[int(FADE_T / DT / 2) - 1] - 0.5) < 0.01 and down[-1] == 0.0


def test_a_switch_back_mid_fade_turns_around_without_a_step():
  w = SmallModelWeight(DT)
  w.update(BIG, False)
  for _ in range(60):
    a = w.update(SMALL, True)
  b = w.update(BIG, True)
  assert 0.0 < b < a and a - b <= DT / FADE_T + 1e-9


def test_handover_limits_the_first_second_after_a_model_change():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.model_switch import ModelHandover
  v = 96 / 3.6
  h = ModelHandover(DT)
  k0 = -0.78 / v ** 2
  assert h.update(0.0, k0, BIG, v, True) == 0.0                       # no change of model: untouched
  prev, lo = k0, []
  for i in range(200):                                                # the small model starts cold: 0, then -1.3
    want = 0.0 if i < 10 else -1.3 / v ** 2
    prev = h.update(want, prev, SMALL, v, True)
    lo.append(prev * v ** 2)
  assert max(lo[:10]) < -0.72                                          # the dip to 0 is not followed (stock: -0.42)
  assert max(abs(b - a) for a, b in zip(lo[:100], lo[1:100])) <= 0.5 * DT + 1e-9
  assert lo[-1] == pytest.approx(-1.3, abs=0.01)                       # and it gets there
  assert h.update(0.0, prev, SMALL, v, True) == 0.0                    # after 2 s: stock again


def test_handover_not_while_lateral_is_off():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.model_switch import ModelHandover
  h = ModelHandover(DT)
  h.update(0.001, 0.001, BIG, 20., False)
  assert h.update(0.0, 0.001, SMALL, 20., False) == 0.0
  assert h.update(0.0, 0.001, SMALL, 20., True) == 0.0
