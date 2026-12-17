# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import StopEndHold, V_START, HOLD_AFTER_STANDSTILL

KPH = 1 / 3.6


def run(h, accel, v, standstill=False, gas=False, active=True, gap=None):
  return h.update(accel, v, standstill, gas, active, gap)


def test_nothing_changes_at_or_above_5_kph():
  h = StopEndHold()
  for v in (V_START, 5.1 * KPH, 8 * KPH, 30.):
    for a in (-3.0, -1.2, -0.4, -0.1, 0.0, 1.5):
      assert run(h, a, v) == a


def test_one_line_from_5_kph_to_the_stop_whatever_the_system_asks():
  h = StopEndHold()
  # route 0000003c first stop: -1.19 when the car comes below 5 kph; later stock values (taper, then the stopping
  # ramp back up) are ignored
  seq = [(4.99, -1.19), (4.0, -1.10), (3.0, -1.0), (2.0, -0.8), (1.0, -0.5), (0.6, -0.83), (0.2, -1.04)]
  out = [run(h, a, v * KPH) for v, a in seq]
  want = [-1.19 + 0.16 * (4.99 - v) for v, _ in seq]
  assert out == pytest.approx(want, abs=1e-6)
  assert out[-1] == pytest.approx(-0.42, abs=0.01)
  assert all(b > a for a, b in zip(out, out[1:], strict=False))   # only ever released, the same slope all the way
  # standing: the value of the line at 0 for the first second, then the stock hold force
  n = round(HOLD_AFTER_STANDSTILL / DT_CTRL)
  o = [run(h, -2.01, 0.0, standstill=True) for _ in range(n + 5)]
  assert o[:n - 1] == pytest.approx([-1.19 + 0.16 * 4.99] * (n - 1), abs=1e-6) and o[-1] == -2.01


def test_the_end_value_follows_from_the_start_value():
  for a5, end in ((-1.19, -0.39), (-1.08, -0.28), (-2.0, -1.2)):
    h = StopEndHold()
    run(h, a5, 5.0 * KPH - 1e-6)
    assert h.profile(0.0) == pytest.approx(end, abs=0.01)


def test_a_line_that_cannot_stop_the_car_is_not_used():
  h = StopEndHold()
  # -0.7 at 5 kph would be zero at 0.6 kph: stock, all the way
  assert [run(h, a, v * KPH) for v, a in ((4.9, -0.7), (3.0, -0.6), (0.5, -0.9))] == [-0.7, -0.6, -0.9]
  assert h.stop_distance(1.0) == float('inf')


def test_released_for_acceleration_gas_and_long_off():
  h = StopEndHold()
  assert run(h, -1.2, 4.9 * KPH) == -1.2 and h.holding
  assert run(h, 0.3, 3 * KPH) == 0.3 and not h.holding       # the lead moved off
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 3 * KPH, gas=True) == -1.5 and not h.holding
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 3 * KPH, active=False) == -1.5 and not h.holding


def test_hysteresis_at_5_kph():
  h = StopEndHold()
  run(h, -1.2, 4.9 * KPH)
  assert run(h, -1.5, 5.2 * KPH) == pytest.approx(-1.2)   # inside the 0.3 kph band: the start of the line
  assert run(h, -1.5, 5.4 * KPH) == -1.5 and not h.holding
  assert run(h, -1.5, 5.1 * KPH) == -1.5                  # and not back in above 5


def test_stop_distance_and_too_close_fallback():
  h = StopEndHold()
  assert run(h, -1.19, 4.99 * KPH, gap=5.4) == pytest.approx(-1.19)
  assert h.stop_distance(4.99 * KPH) == pytest.approx(1.10, abs=0.03)
  # 5.4 m to the lead leaves 4.3 m: the line
  assert run(h, -1.0, 3 * KPH, gap=4.8) == pytest.approx(-1.19 + 0.16 * 1.99, abs=1e-6)
  # 2.3 m at 3 kph: under 2.0 m would be left -> stock, because it brakes harder
  assert run(h, -1.8, 3 * KPH, gap=2.3) == -1.8
  # and never lighter than the line in that case
  assert run(h, -0.3, 3 * KPH, gap=2.3) == pytest.approx(-1.19 + 0.16 * 1.99, abs=1e-6)
